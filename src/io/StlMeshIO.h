#pragma once

#include <QString>
#include <QVector3D>
#include <array>
#include <vector>

namespace gt::io {

struct StlMeshData {
    std::vector<QVector3D> vertices;
    std::vector<std::array<int, 3>> faces;
};

class StlMeshIO {
public:
    static bool loadAsciiOrBinary(const QString& filePath,
                                  StlMeshData& meshData,
                                  QString* errorMessage = nullptr);
};

} // namespace gt::io
