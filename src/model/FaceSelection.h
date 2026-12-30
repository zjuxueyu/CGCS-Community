#pragma once
#include "model/GuiModel.h"
#include <QCryptographicHash>
#include <cmath>

namespace gt::model {
// The face indices are local to each initial mesh. The contact itself is
// stored as ordinary SI solver data, so results do not depend on a view.
inline QString faceGeometryKey(const GeneralizedNode& body) {
    QCryptographicHash hash(QCryptographicHash::Sha256);
    auto bytes=[&](const auto& array) {
        hash.addData(QByteArrayView(reinterpret_cast<const char*>(array.data()),
                                    qsizetype(array.size()*sizeof(array[0]))));
    };
    // ProjectFileService serializes mesh coordinates to micrometres.
    // Fingerprint that representation, not transient GPU float bits.
    std::vector<qint64> xyz;
    xyz.reserve(body.meshVertices.size()*3);
    for(const auto& v:body.meshVertices)
        for(int axis=0;axis<3;++axis) xyz.push_back(std::llround(double(v[axis])/1.e-6));
    bytes(xyz);bytes(body.meshFaces);
    return QString::fromLatin1(hash.result().toHex());
}
QJsonObject planarFromFaces(const GuiModel& m, int master, int first, int slave, int second,
                             double stiffness, double mu,
                             bool reverse=false);
// Finite surfaces in initial world coordinates. No section plane is needed.
QJsonObject surfaceFromFaces(const GuiModel& m, int master, int first, int slave, int second,
                             double stiffness, double mu, bool reverse=false);
QString checkFaceReferences(const GuiModel& m, const QJsonObject& options);
}
