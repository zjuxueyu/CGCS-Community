// ANSYS APDL → CGCS importer tests (AnsysApdlFileService).
// Synthetic command streams cover the interpreter (parameters, *DO/*IF, macros, *VREAD with Fortran
// formats, solid model meshing, NUMMRG, selections/components, INISTATE, CDWRITE blocks).
// Optional arguments: <small sample.txt> <full sample.txt> [output dir] run the real ANSYS samples and
// save the converted .cgcs models.
#include "io/AnsysApdlFileService.h"
#include "analysis/BeamBending.h"
#include "io/ProjectFileService.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QTemporaryDir>

#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {

int checks = 0;

void check(bool value, const char* text) {
    ++checks;
    if (!value) {
        throw std::runtime_error(text);
    }
}

bool near(double a, double b, double tolerance = 1.0e-9) {
    return std::abs(a - b) <= tolerance * std::max({1.0, std::abs(a), std::abs(b)});
}

void write(const QString& path, const QByteArray& bytes) {
    QFile file(path);
    check(file.open(QIODevice::WriteOnly) && file.write(bytes) == bytes.size(), "fixture write");
}

gt::model::GuiModel load(const QString& path, QString* log = nullptr) {
    gt::model::GuiModel model;
    QString message;
    const bool ok = gt::io::AnsysApdlFileService::loadGuiModel(path, model, &message);
    if (log != nullptr) {
        *log = message;
    }
    if (!ok) {
        std::cerr << message.toLocal8Bit().constData() << std::endl;
    }
    check(ok, "APDL import succeeds");
    return model;
}

// Point loads from the ANSYS file; CGCS adds its own self-weight group when densities are given.
std::vector<gt::model::PointLoad> importedLoads(const gt::model::GuiModel& model) {
    std::vector<gt::model::PointLoad> loads;
    for (const auto& load : model.loads()) {
        if (load.groupId != model.selfWeightGroupId()) loads.push_back(load);
    }
    return loads;
}

const gt::model::Constraint* constraintAt(const gt::model::GuiModel& model, int subnode) {
    for (const auto& c : model.constraints()) {
        if (c.subnodeIds.size() == 1 && c.subnodeIds.front() == subnode) return &c;
    }
    return nullptr;
}

void controlFlowMacrosAndVread(const QTemporaryDir& temp) {
    write(temp.filePath("table.txt"),
          "     1   0.500   1.000\n"
          "    2,   2.0,    3500\n");
    const QString path = temp.filePath("links.mac");
    write(path,
          "/PREP7\n"
          "*CREATE,mkpts,mac\n"
          "*DO,i,1,ARG1\n"
          "  K,i,(i-1)*2.0,0,0      ! keypoints along x\n"
          "*ENDDO\n"
          "*END\n"
          "nkp = 3\n"
          "mkpts,nkp\n"
          "*DIM,tab,ARRAY,2,3\n"
          "*VREAD,tab(1,1),'C:\\nowhere\\table',txt,,JIK,3,2\n"
          "(1F6.0,2F8.3)\n"
          "ET,1,LINK10\n"
          "R,1,1e-4,0.002\n"
          "MP,EX,1,2e11\n"
          "MP,DENS,1,7850\n"
          "*DO,j,1,2\n"
          "  K,10+j,tab(j,2),tab(j,3),5\n"
          "*ENDDO\n"
          "L,1,2\n"
          "L,2,3\n"
          "L,3,11 $ L,1,12\n"
          "LESIZE,ALL,,,2\n"
          "LMESH,ALL\n"
          "*IF,nkp,GT,2,THEN\n"
          "  DK,1,ALL\n"
          "*ELSE\n"
          "  DK,2,ALL\n"
          "*ENDIF\n"
          "DK,3,UX,0,,,UY,UZ\n"
          "FK,2,FZ,-1000\n"
          "/SOLU\n"
          "ANTYPE,STATIC\n"
          "SOLVE\n"
          "FINISH\n");
    check(gt::io::AnsysApdlFileService::isApdlFile(path), "macro extension is APDL");
    QString log;
    const gt::model::GuiModel model = load(path, &log);
    check(model.elements().size() == 8, "4 lines x 2 divisions give 8 LINK10 elements");
    check(model.generalizedNodes().size() == 9, "5 keypoint nodes + 4 interior nodes");
    // Keypoints 11/12 come from the *VREAD table: fixed-width, comma-terminated and implied decimals.
    const auto* kp11 = model.findSubnode(4);
    const auto* kp12 = model.findSubnode(5);
    check(kp11 != nullptr && kp12 != nullptr, "keypoint nodes numbered first");
    check(near(kp11->preciseLocalCoord(0), 0.5) && near(kp11->preciseLocalCoord(1), 1.0) && near(kp11->preciseLocalCoord(2), 5.0),
          "fixed-width *VREAD record");
    check(near(kp12->preciseLocalCoord(0), 2.0) && near(kp12->preciseLocalCoord(1), 3.5), "comma-terminated field and implied decimals");
    for (const auto& element : model.elements()) {
        check(element.role == QStringLiteral("Cable"), "LINK10 KEYOPT(3)=0 is tension-only cable");
        check(near(element.stiffness, 2e11 * 1e-4), "EA from real constant area");
        const auto* a = model.findSubnode(element.subnodeIds[0]);
        const auto* b = model.findSubnode(element.subnodeIds[1]);
        const double length = (b->preciseLocalCoord - a->preciseLocalCoord).norm();
        check(near(element.restLength, length * (1.0 - 0.002)), "LINK10 ISTRN rest length L(1-ISTRN)");
        check(element.forceValue > 0.0, "initial tension recorded");
    }
    check(model.elements().front().id == 1 && model.elements().back().id == 8, "LMESH numbers elements from max+1");
    check(model.constraints().size() == 2, "DK in the taken *IF branch plus DK with Lab2/Lab3");
    const auto* fixed1 = constraintAt(model, 1);
    check(fixed1 != nullptr && fixed1->fixedTranslations[0] && fixed1->fixedRotations[2], "DK,ALL fixes all six DOFs");
    const auto* fixed3 = constraintAt(model, 3);
    check(fixed3 != nullptr && fixed3->fixedTranslations[0] && fixed3->fixedTranslations[1] && fixed3->fixedTranslations[2]
              && !fixed3->fixedRotations[0],
          "DK Lab2..Lab6 labels");
    const std::vector<gt::model::PointLoad> loads = importedLoads(model);
    check(loads.size() == 1 && loads.front().targetSubnodeId == 2 && near(loads.front().preciseForce(2), -1000.0),
          "FK transferred to keypoint node");
    check(model.findLoadGroup(loads.front().groupId)->name.contains(QStringLiteral("静力")), "load step named by ANTYPE");
    check(log.contains(QStringLiteral("table.txt")), "external data file reported");
}

void beamsMergeAndMass(const QTemporaryDir& temp) {
    const QString path = temp.filePath("beams.txt");
    write(path,
          "/PREP7\n"
          "ET,1,BEAM188\n"
          "ET,2,MASS21\n"
          "MP,EX,1,2.06e11\n"
          "MP,PRXY,1,0.3\n"
          "MP,DENS,1,7850\n"
          "SECTYPE,1,BEAM,CTUBE\n"
          "SECDATA,0.09,0.1\n"
          "SECTYPE,2,BEAM,I\n"
          "SECDATA,0.2,0.2,0.3,0.01,0.01,0.008\n"
          "N,1,0,0,0\n"
          "N,2,0,0,3\n"
          "N,3,4,0,3\n"
          "N,4,4,0,3.00001\n"
          "N,100,0,1,0\n"
          "TYPE,1 $ MAT,1 $ SECNUM,1\n"
          "EN,10,1,2,100\n"
          "SECNUM,2\n"
          "E,2,4,100\n"
          "TYPE,2 $ REAL,5\n"
          "R,5,0,0,12.5\n"
          "E,3\n"
          "NUMMRG,NODE\n"
          "D,1,ALL\n");
    check(gt::io::AnsysApdlFileService::isApdlFile(path), "APDL content in a .txt file is detected");
    const gt::model::GuiModel model = load(path);
    check(model.beamElements().size() == 2 && model.elements().empty(), "two BEAM188 elements");
    check(model.generalizedNodes().size() == 3, "merged node and orientation node are not imported");
    const auto* column = model.findBeamElement(10);
    check(column != nullptr, "EN keeps the element number");
    check(near(column->localYHint(0), 1.0) && near(column->localYHint(1), 0.0, 1e-12), "node K puts local z in the I-J-K plane");
    check(near(column->area, std::numbers::pi * (0.1 * 0.1 - 0.09 * 0.09)), "CTUBE area");
    check(near(column->inertiaY, std::numbers::pi / 4.0 * (std::pow(0.1, 4) - std::pow(0.09, 4))), "CTUBE inertia");
    check(column->sectionLibraryKind == QStringLiteral("circular"), "CTUBE mapped to the CGCS circular section");
    check(column->formulation == gt::model::timoshenkoBeam && near(gt::analysis::beamShearFactors(*column).alongY, 0.5),
          "tube transverse shear stiffness");
    const auto* girder = model.findBeamElement(11);
    check(girder != nullptr && girder->endSubnodeId == 3, "E numbers max+1 and NUMMRG keeps the lower node");
    const gt::math::Vector3 expectedY = gt::math::Vector3(0.0, -3.0, -1.0) / std::sqrt(10.0);
    check((girder->localYHint - expectedY).norm() < 1e-9, "orientation with an oblique K node");
    check(near(girder->area, 0.00624) && near(girder->inertiaY, 9.876799999999999e-05, 1e-6), "I section properties");
    check(girder->sectionLibraryKind == QStringLiteral("h"), "symmetric I mapped to the H shape");
    const auto factors = gt::analysis::beamShearFactors(*girder);
    check(near(factors.alongY, 0.004 / 0.00624) && near(factors.alongZ, 0.00224 / 0.00624), "H shear axes");
    const auto* node3 = model.findGeneralizedNode(3);
    check(node3 != nullptr && near(node3->mass, 12.5, 1e-6), "MASS21 becomes node mass");
    check(model.constraints().size() == 1 && model.constraints().front().fixedRotations[0], "D,ALL fixes rotations");
}

void arbitraryBeamShear(const QTemporaryDir& temp) {
    const QString path = temp.filePath("asec.txt");
    write(path, "/PREP7\n/UNITS,MPA\nET,1,BEAM188\nMP,EX,1,206000\nMP,PRXY,1,0.3\n"
                "SECTYPE,1,BEAM,ASEC\nSECDATA,5000,20000,0,18000,0,15000,0,0,0,0,0,0,0.32,0.78\n"
                "N,1,0,0,0\nN,2,1000,0,0\nTYPE,1\nMAT,1\nSECNUM,1\nE,1,2\n");
    const auto model = load(path);
    check(model.beamElements().size() == 1, "arbitrary beam");
    const auto factors = gt::analysis::beamShearFactors(model.beamElements().front());
    check(near(factors.alongY, 0.78) && near(factors.alongZ, 0.32), "ASEC TSxz and TSxy are dimensionless");
}

void areasPrestressAndResults(const QTemporaryDir& temp) {
    const QString path = temp.filePath("membrane.inp");
    write(path,
          "/PREP7\n"
          "ET,1,LINK180\n"
          "ET,2,SHELL181\n"
          "KEYOPT,2,1,1\n"
          "MP,EX,1,1.6e11\n"
          "MP,EX,2,1e9\n"
          "MP,PRXY,2,0.4\n"
          "SECTYPE,1,LINK\n"
          "SECDATA,4e-4\n"
          "SECTYPE,2,SHELL\n"
          "SECDATA,0.001\n"
          "K,1,0,0,0\n"
          "K,2,2,0,0\n"
          "K,3,2,1,0\n"
          "K,4,0,1,0\n"
          "L,1,2 $ L,2,3 $ L,3,4 $ L,4,1\n"
          "LSEL,S,LINE,,1,3,2\n"
          "LESIZE,ALL,,,4\n"
          "LSEL,S,LINE,,2,4,2\n"
          "LESIZE,ALL,,,2\n"
          "ALLSEL\n"
          "LATT,1,,1,,,,1\n"
          "LSEL,S,LINE,,1\n"
          "LMESH,ALL\n"
          "ALLSEL\n"
          "A,1,2,3,4\n"
          "AATT,2,,2,,2\n"
          "AMESH,ALL\n"
          "ESEL,S,TYPE,,1\n"
          "CM,CABLES,ELEM\n"
          "INISTATE,SET,DTYP,EPEL\n"
          "INISTATE,DEFINE,ALL,,,,0.001\n"
          "ESEL,S,TYPE,,2\n"
          "INISTATE,SET,DTYP,STRE\n"
          "INISTATE,DEFINE,ALL,,,,2e6,2e6\n"
          "ALLSEL\n"
          "D,ALL,UZ\n"
          "/SOLU\n"
          "SOLVE\n"
          "/POST1\n"
          "*GET,ux5,NODE,5,U,X\n"
          "CMSEL,S,CABLES\n"
          "INISTATE,DELE,ALL\n"
          "zeroArea = 0\n"
          "INISTATE,DEFINE,ALL,,,,ux5/zeroArea\n"
          "PLNSOL,U,SUM\n");
    check(gt::io::AnsysApdlFileService::looksLikeApdl(path), "APDL .inp detected by content");
    QString log;
    const gt::model::GuiModel model = load(path, &log);
    int cables = 0;
    int membranes = 0;
    for (const auto& element : model.elements()) {
        if (gt::model::isMembraneElement(element)) {
            ++membranes;
            const auto* a = model.findSubnode(element.subnodeIds[0]);
            const auto* b = model.findSubnode(element.subnodeIds[1]);
            const double current = (b->preciseLocalCoord - a->preciseLocalCoord).squaredNorm();
            check(element.referenceMetric[0] < current, "membrane prestress shortens the reference metric");
            check(near(element.thickness, 0.001) && near(element.stiffness, 1e9 * 0.001), "shell section thickness");
        } else {
            ++cables;
            check(element.role == QStringLiteral("Cable"), "prestressed LINK180 is a cable");
            check(near(element.restLength, 0.5 / 1.001), "EPEL rest length L/(1+eps) kept despite results-dependent redefinition");
            check(near(element.forceValue, 1.6e11 * 4e-4 * 0.001), "initial force EA*eps");
        }
    }
    check(cables == 4, "line 1 meshed with 4 cable elements");
    check(membranes == 16, "4x2 mapped quads split into 16 triangles");
    check(model.generalizedNodes().size() == 15, "membrane shares the cable nodes on its edge");
    check(model.constraints().size() == 15, "D,ALL applies to every selected node");
    check(log.contains(QStringLiteral("依赖求解结果")), "results-dependent statements reported");
}

QByteArray fixed(std::initializer_list<long long> values, int width) {
    QByteArray line;
    for (long long v : values) line += QByteArray::number(v).rightJustified(width, ' ');
    return line + "\n";
}

void cdbBlocks(const QTemporaryDir& temp) {
    QByteArray cdb =
        "/COM,ANSYS RELEASE 2020 R2\n"
        "/PREP7\n"
        "ET,1,180\n"
        "ET,2,188\n"
        "MPDATA,R5.0, 1,EX  ,       1, 1,  2.00000000E+11,\n"
        "MPDATA,R5.0, 1,DENS,       1, 1,  7850.0000    ,\n"
        "RLBLOCK,       1,       1,       6,       7\n"
        "(2i8,6g16.9)\n"
        "(7g16.9)\n"
        "       1       1  1.00000000E-04\n"
        "SECTYPE,   2, BEAM, RECT, rect, 0\n"
        "SECDATA,0.05,0.1\n"
        "NBLOCK,6,SOLID,       3,       3\n"
        "(3i9,6e21.13e3)\n";
    auto node = [](int id, std::initializer_list<double> xyz) {
        QByteArray line = QByteArray::number(id).rightJustified(9, ' ') + QByteArray("0").rightJustified(9, ' ')
                          + QByteArray("0").rightJustified(9, ' ');
        for (double v : xyz) line += QByteArray::number(v, 'E', 13).rightJustified(21, ' ');
        return line + "\n";
    };
    cdb += node(1, {0.0, 0.0, 0.0});
    cdb += node(2, {1.0});
    cdb += node(3, {1.0, 1.0});
    cdb += "N,R5.3,LOC,       -1,\n"
           "EBLOCK,19,SOLID,       2,       2\n"
           "(19i9)\n";
    cdb += fixed({1, 1, 1, 1, 0, 0, 0, 0, 2, 0, 1, 1, 2}, 9);
    cdb += fixed({1, 2, 1, 2, 0, 0, 0, 0, 2, 0, 2, 2, 3}, 9);
    cdb += "       -1\n"
           "D,       1,UX  ,  0.00000000    ,  0.00000000\n"
           "D,       1,UY  ,  0.00000000    ,  0.00000000\n"
           "D,       1,UZ  ,  0.00000000    ,  0.00000000\n"
           "F,       3,FY  , -500.000000    ,  0.00000000\n"
           "FINISH\n";
    const QString path = temp.filePath("model.cdb");
    write(path, cdb);
    const gt::model::GuiModel model = load(path);
    check(model.elements().size() == 1 && model.beamElements().size() == 1, "EBLOCK link and beam");
    check(near(model.elements().front().area, 1e-4) && near(model.elements().front().elasticModulus, 2e11), "RLBLOCK area and MPDATA");
    const auto* beam = model.findBeamElement(2);
    check(beam != nullptr && near(beam->area, 0.005) && near(beam->inertiaY, 0.05 * 0.001 / 12.0) && near(beam->inertiaZ, 0.1 * 0.05 * 0.05 * 0.05 / 12.0),
          "RECT section from SECDATA");
    const auto* n3 = model.findSubnode(3);
    check(n3 != nullptr && near(n3->preciseLocalCoord(0), 1.0) && near(n3->preciseLocalCoord(1), 1.0), "NBLOCK with omitted trailing zeros");
    const std::vector<gt::model::PointLoad> loads = importedLoads(model);
    check(model.constraints().size() == 1 && loads.size() == 1 && near(loads.front().preciseForce(1), -500.0),
          "CDB constraints and loads");
}

void detection(const QTemporaryDir& temp) {
    const QString legacy = temp.filePath("legacy.txt");
    write(legacy, "GTM_MODEL 2\n\n[SUBNODES]\n1 1 0 1.5 0\n2 2 1.5 1.5 0\n");
    check(!gt::io::AnsysApdlFileService::isApdlFile(legacy), "legacy CGCS txt is not APDL");
    const QString abaqus = temp.filePath("abaqus.inp");
    write(abaqus, "*Heading\n*Node\n1, 0., 0., 0.\n2, 1., 0., 0.\n*Element, type=T3D2\n1, 1, 2\n");
    check(!gt::io::AnsysApdlFileService::isApdlFile(abaqus), "Abaqus input is not APDL");
    const QString missing = temp.filePath("missing.mac");
    write(missing, "*DIM,a,ARRAY,3\n*VREAD,a(1),'nofile',txt\n(3F8.3)\n");
    gt::model::GuiModel model;
    QString message;
    check(!gt::io::AnsysApdlFileService::loadGuiModel(missing, model, &message) && message.contains(QStringLiteral("nofile")),
          "missing *VREAD file is a clear error");
}

void realSample(const QString& path, const QString& outputDir, bool full) {
    QString log;
    const gt::model::GuiModel model = load(path, &log);
    std::cout << "---- " << QFileInfo(path).fileName().toLocal8Bit().constData() << "\n"
              << log.toLocal8Bit().constData() << std::endl;
    if (!outputDir.isEmpty()) {
        QFile logFile(QDir(outputDir).filePath(QFileInfo(path).completeBaseName() + QStringLiteral(".log.txt")));
        if (logFile.open(QIODevice::WriteOnly)) logFile.write(log.toUtf8());
    }
    if (!full) {
        int cables = 0;
        int struts = 0;
        for (const auto& element : model.elements()) {
            (element.role == QStringLiteral("Cable") ? cables : struts) += 1;
        }
        check(model.generalizedNodes().size() == 26, "small sample: 26 keypoint nodes");
        check(cables == 40 && struts == 9, "small sample: 40 LINK10 cables and 9 LINK180 struts");
        check(model.constraints().size() == 8, "small sample: 8 DK supports");
    } else {
        int cables = 0;
        int membranes = 0;
        for (const auto& element : model.elements()) {
            if (gt::model::isMembraneElement(element)) ++membranes;
            else if (element.role == QStringLiteral("Cable")) ++cables;
        }
        check(!model.beamElements().empty() && membranes > 0, "full sample: beams and membranes");
        check(cables == 4900 + 370 + 2608, "full sample: upper, ring and lower cables keep their prestress");
    }
    if (!outputDir.isEmpty()) {
        QString error;
        const QString out = QDir(outputDir).filePath(QFileInfo(path).completeBaseName() + QStringLiteral(".cgcs"));
        check(gt::io::ProjectFileService::saveGuiModel(out, model, &error), "converted model saves as .cgcs");
        gt::model::GuiModel reloaded;
        check(gt::io::ProjectFileService::loadGuiModel(out, reloaded, &error), "converted .cgcs reloads");
        check(reloaded.elements().size() == model.elements().size() && reloaded.beamElements().size() == model.beamElements().size(),
              "round trip keeps the elements");
        std::cout << "saved " << out.toLocal8Bit().constData() << std::endl;
    }
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        QTemporaryDir temp;
        check(temp.isValid(), "temporary directory");
        controlFlowMacrosAndVread(temp);
        beamsMergeAndMass(temp);
        arbitraryBeamShear(temp);
        areasPrestressAndResults(temp);
        cdbBlocks(temp);
        detection(temp);
        const QString outputDir = argc > 3 ? QString::fromLocal8Bit(argv[3]) : QString();
        if (argc > 1) realSample(QString::fromLocal8Bit(argv[1]), outputDir, false);
        if (argc > 2) realSample(QString::fromLocal8Bit(argv[2]), outputDir, true);
    } catch (const std::exception& error) {
        std::cerr << "FAIL " << error.what() << " (after " << checks << " checks)" << std::endl;
        return 1;
    }
    std::cout << "PASS ansys apdl import CHECKS=" << checks << std::endl;
    return 0;
}
