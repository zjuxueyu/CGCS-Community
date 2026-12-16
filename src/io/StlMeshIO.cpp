#include "io/StlMeshIO.h"

#include <QByteArray>
#include <QDataStream>
#include <QFile>
#include <QRegularExpression>
#include <QStringList>
#include <unordered_map>

namespace {

struct VecKey {
    long long x = 0;
    long long y = 0;
    long long z = 0;

    bool operator==(const VecKey& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct VecKeyHasher {
    std::size_t operator()(const VecKey& key) const noexcept {
        const std::size_t h1 = std::hash<long long>{}(key.x);
        const std::size_t h2 = std::hash<long long>{}(key.y);
        const std::size_t h3 = std::hash<long long>{}(key.z);
        return h1 ^ (h2 << 1U) ^ (h3 << 2U);
    }
};

VecKey makeKey(const QVector3D& value) {
    constexpr double scale = 1.0e8;
    return VecKey{
        static_cast<long long>(std::llround(static_cast<double>(value.x()) * scale)),
        static_cast<long long>(std::llround(static_cast<double>(value.y()) * scale)),
        static_cast<long long>(std::llround(static_cast<double>(value.z()) * scale))
    };
}

int appendUniqueVertex(const QVector3D& vertex,
                       std::vector<QVector3D>& vertices,
                       std::unordered_map<VecKey, int, VecKeyHasher>& indexMap) {
    const VecKey key = makeKey(vertex);
    const auto it = indexMap.find(key);
    if (it != indexMap.end()) {
        return it->second;
    }
    const int index = static_cast<int>(vertices.size());
    vertices.push_back(vertex);
    indexMap.emplace(key, index);
    return index;
}

bool parseAsciiStl(const QByteArray& bytes,
                   gt::io::StlMeshData& meshData,
                   QString* errorMessage) {
    const QString text = QString::fromUtf8(bytes);
    const QStringList lines = text.split(QRegularExpression(QStringLiteral("[\r\n]+")), Qt::SkipEmptyParts);
    std::vector<QVector3D> vertices;
    std::vector<std::array<int, 3>> faces;
    std::unordered_map<VecKey, int, VecKeyHasher> indexMap;
    std::vector<int> faceIndices;
    faceIndices.reserve(3);

    for (const QString& rawLine : lines) {
        const QString line = rawLine.trimmed();
        if (!line.startsWith(QStringLiteral("vertex "), Qt::CaseInsensitive)) {
            continue;
        }
        const QStringList parts = line.split(QRegularExpression(QStringLiteral("\\s+")), Qt::SkipEmptyParts);
        if (parts.size() < 4) {
            continue;
        }
        bool okX = false;
        bool okY = false;
        bool okZ = false;
        const float x = parts.at(1).toFloat(&okX);
        const float y = parts.at(2).toFloat(&okY);
        const float z = parts.at(3).toFloat(&okZ);
        if (!okX || !okY || !okZ) {
            continue;
        }

        faceIndices.push_back(appendUniqueVertex(QVector3D(x, y, z), vertices, indexMap));
        if (faceIndices.size() == 3) {
            faces.push_back({faceIndices[0], faceIndices[1], faceIndices[2]});
            faceIndices.clear();
        }
    }

    if (faces.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The STL file did not contain readable triangle data.");
        }
        return false;
    }

    meshData.vertices = std::move(vertices);
    meshData.faces = std::move(faces);
    return true;
}

bool parseBinaryStl(const QByteArray& bytes,
                    gt::io::StlMeshData& meshData,
                    QString* errorMessage) {
    if (bytes.size() < 84) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The STL file is too small to contain binary mesh data.");
        }
        return false;
    }

    QDataStream stream(bytes);
    stream.setByteOrder(QDataStream::LittleEndian);
    stream.setFloatingPointPrecision(QDataStream::SinglePrecision);
    stream.skipRawData(80);

    quint32 triangleCount = 0;
    stream >> triangleCount;
    if (triangleCount == 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The STL file does not contain any triangles.");
        }
        return false;
    }

    const qint64 expectedSize = 84ll + static_cast<qint64>(triangleCount) * 50ll;
    if (bytes.size() < expectedSize) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The binary STL file is truncated.");
        }
        return false;
    }

    std::vector<QVector3D> vertices;
    std::vector<std::array<int, 3>> faces;
    std::unordered_map<VecKey, int, VecKeyHasher> indexMap;
    faces.reserve(triangleCount);

    for (quint32 triIdx = 0; triIdx < triangleCount; ++triIdx) {
        float normalX = 0.0f;
        float normalY = 0.0f;
        float normalZ = 0.0f;
        Q_UNUSED(normalX);
        Q_UNUSED(normalY);
        Q_UNUSED(normalZ);
        stream >> normalX >> normalY >> normalZ;

        std::array<int, 3> face{};
        for (int vertexIdx = 0; vertexIdx < 3; ++vertexIdx) {
            float x = 0.0f;
            float y = 0.0f;
            float z = 0.0f;
            stream >> x >> y >> z;
            face[vertexIdx] = appendUniqueVertex(QVector3D(x, y, z), vertices, indexMap);
        }

        quint16 attributeCount = 0;
        stream >> attributeCount;
        Q_UNUSED(attributeCount);
        faces.push_back(face);
    }

    meshData.vertices = std::move(vertices);
    meshData.faces = std::move(faces);
    return true;
}

} // namespace

namespace gt::io {

bool StlMeshIO::loadAsciiOrBinary(const QString& filePath,
                                  StlMeshData& meshData,
                                  QString* errorMessage) {
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }

    const QByteArray bytes = file.readAll();
    if (bytes.isEmpty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The STL file is empty.");
        }
        return false;
    }

    const QByteArray trimmedHeader = bytes.left(256).trimmed().toLower();
    const bool looksAscii = trimmedHeader.startsWith("solid") && bytes.contains("facet") && bytes.contains("vertex");
    if (looksAscii) {
        if (parseAsciiStl(bytes, meshData, errorMessage)) {
            return true;
        }
    }

    return parseBinaryStl(bytes, meshData, errorMessage);
}

} // namespace gt::io
