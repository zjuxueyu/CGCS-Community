#pragma once

#include <QJsonObject>
#include <QList>
#include <QMatrix4x4>
#include <QString>
#include <QStringList>
#include <QVector3D>
#include <array>
#include <vector>

#include "math/LinearAlgebra.h"
#include "model/GuiModel.h"
#include "modelling/SolidModelingKernel.h"

// 几何模块的实体就是结构模型中的刚体：刚体（网格 + 子节点）由实体生成，记下来源对象、对象版本与
// 恢复刚体位姿用的参考点；实体修改后按这些信息重建刚体，并把已有子节点映射到新外形上；刚体在建模中
// 被移动/旋转/镜像/复制后，由参考点求出变换，几何对象随之改变。
namespace gt::geometry {

// 几何坐标 → 世界坐标的刚体变换：world = R·p + t（R 为正交阵，行列式为 -1 时含镜像）。
struct RigidTransform {
    std::array<double, 9> rotation = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};  // 行优先
    std::array<double, 3> translation = {0.0, 0.0, 0.0};

    gt::math::Vector3 map(const gt::math::Vector3& point) const;
    gt::math::Vector3 mapInverse(const gt::math::Vector3& point) const;
    QVector3D map(const QVector3D& point) const;
    QVector3D mapInverse(const QVector3D& point) const;
    bool isIdentity(double tolerance) const;
    // 不含镜像（行列式为正）。
    bool isProper() const;
    QMatrix4x4 toMatrix() const;
    // 取矩阵的旋转（正交化）与平移部分。
    static RigidTransform fromMatrix(const QMatrix4x4& matrix);
};

// 刚体的生成设置（随关联保存；改了设置后各刚体按新设置重建）。
struct RigidBodySettings {
    int meshQuality = 1;    // 0 粗 1 中 2 细
    double density = 0.0;   // 新刚体的密度 kg/m³，0 表示不计质量
    gt::modelling::solid::AnchorOptions anchors;

    QJsonObject toJson() const;
    static RigidBodySettings fromJson(const QJsonObject& object);
};

struct BodyLink {
    QList<int> objectIds;
    QList<qint64> revisions;
    // 恢复位姿用的网格顶点（序号）及其几何坐标：刚体被移动/旋转/复制后据此求出当前变换。
    std::vector<int> referenceIndices;
    std::vector<QVector3D> referencePoints;
    // 生成时源形体的拓扑签名与按规则生成的子节点名称。
    QString topology;
    QStringList generatedNames;
    RigidBodySettings settings;
    // 上次对上时实体与刚体共同的名称：据此判断是哪一边改了名。
    QString name;
    // 已有结构刚体接入几何后，保留其连接点和运动副导向点，仅随实体整体变换。
    bool preserveAnchors = false;

    QJsonObject toJson() const;
    static bool fromJson(const QJsonObject& object, BodyLink* link);
    // 首次接入或刚体在建模中被移动/复制后：在当前网格上选取参考点，绑定对象与版本。
    void rebase(const gt::model::GeneralizedNode& node, int objectId, qint64 revision);
};

struct BuiltBody {
    std::vector<QVector3D> vertices;  // 世界坐标
    std::vector<std::array<int, 3>> faces;
    std::vector<int> faceGroups;
    std::vector<QString> anchorNames;
    std::vector<gt::math::Vector3> anchorPoints;  // 世界坐标
    double volume = 0.0;
    BodyLink link;
    QString error;

    bool ok() const noexcept { return error.isEmpty(); }
};

// 由实体生成刚体网格与子节点。
BuiltBody buildBody(const gt::modelling::solid::Shape& shape,
                    const RigidBodySettings& settings,
                    const RigidTransform& transform,
                    const QList<int>& objectIds,
                    const QList<qint64>& revisions);

// 由刚体网格上的参考顶点求出当前的几何 → 世界变换（先试纯旋转，对不上再试含镜像的）；
// residual 为参考点拟合误差（世界长度）。
bool recoverTransform(const gt::model::GeneralizedNode& node,
                      const BodyLink& link,
                      RigidTransform* transform,
                      double* residual = nullptr);
// 拟合是否可信（相对刚体尺寸的容差）。
bool transformTrusted(const gt::model::GeneralizedNode& node, double residual);

// 一个关联刚体的同步结果。
struct BodySync {
    int nodeId = 0;
    QString nodeName;
    BuiltBody body;
    std::vector<gt::math::Vector3> subnodeCoords;  // 与 node.subnodes 等长
    std::vector<gt::model::Subnode> additions;
    std::vector<int> deactivateIds;
    // 改名的子节点（拓扑改变后保留下来的规则子节点改用新外形上重合规则子节点的名称，或避开重名）。
    std::vector<std::pair<int, QString>> renames;
    int byName = 0;
    int byParameter = 0;
    int byProjection = 0;
    struct Moved {
        int subnodeId = 0;
        QString name;
        double distance = 0.0;
    };
    // 拓扑改变后不在新外形上（也不在其内部）、投影到最近表面且连有单元/约束/荷载的子节点（需要用户检查）。
    std::vector<Moved> projected;
    QString error;
    // 刚体网格已被改动（变形、镜像、合并等），再也对不上几何对象：应断开关联。
    bool transformLost = false;

    bool ok() const noexcept { return error.isEmpty(); }
};

// oldShape 为上次同步时的源形体（本次会话内可从几何历史取得，没有则为空）：拓扑不变时据此按
// 子形体参数映射用户自加的子节点。settings 为重建用的设置（一般即 link.settings）。
BodySync syncBody(const gt::model::GuiModel& model,
                  const gt::model::GeneralizedNode& node,
                  const BodyLink& link,
                  const gt::modelling::solid::Shape& oldShape,
                  const gt::modelling::solid::Shape& newShape,
                  const QList<qint64>& newRevisions,
                  const RigidBodySettings& settings);

} // namespace gt::geometry
