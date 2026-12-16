#include "io/AiImportWorkflow.h"
#include "dialogs/AiImportQuestionDialog.h"
#include <QApplication>
#include <QFontDatabase>
#include <QFontMetrics>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <cmath>
#include <iostream>
#include <stdexcept>

using O = QJsonObject;
using A = QJsonArray;
using Workflow = gt::io::AiImportWorkflow;
int checks = 0;
QString snapshotPath;
void check(bool pass, const char* name) {
    ++checks;
    if (!pass) throw std::runtime_error(name);
}
bool ok(const O& r) { return r.value("ok").toBool(); }
O call(Workflow& w, const O& request) {
    const auto r = w.execute(request);
    if (!ok(r)) throw std::runtime_error(QJsonDocument(r).toJson().toStdString());
    return r.value("data").toObject();
}
void write(const QString& path, const QByteArray& text) {
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(text) != text.size()) throw std::runtime_error("fixture write failed");
}
A evidence(const QString& file = "1", int first = 1, int last = 1) {
    return A{O{{"file", file}, {"first", first}, {"last", last}}};
}
void submit(Workflow& w, const QString& stage, O record) {
    if (stage != "sources" && !record.contains("evidence")) record.insert("evidence", evidence());
    call(w, {{"action", "submit"}, {"stage", stage}, {"records", A{record}}});
}
void finish(Workflow& w, const QString& stage, int count) {
    call(w, {{"action", "finish"}, {"stage", stage}, {"expected_count", count}, {"note", "Fixture source coverage and count checked."}});
}
O node(const QString& id, double x, double y = 0) {
    return {{"id", id}, {"context", "mm"}, {"xyz", A{x, y, 0}}, {"evidence", evidence()}};
}
void setup(Workflow& w, const QString& input, bool readTable = true) {
    call(w, {{"action", "start"}, {"path", input}});
    check(!ok(w.execute({{"action", "export"}, {"path", input + "/bad.cgcs"}})), "export requires completed workflow");
    check(!ok(w.execute({{"action", "submit"}, {"stage", "nodes"}, {"records", A{node("n1", 0)}}})), "cannot skip sources stage");
    submit(w, "sources", {{"id", "1"}, {"disposition", "use"}, {"reason", "Model definition and explicit units"}});
    submit(w, "sources", {{"id", "2"}, {"disposition", "use"}, {"reason", "Node table from another file"}});
    finish(w, "sources", 2);
    call(w, {{"action", "read"}, {"file", "1"}, {"first", 1}, {"count", 200}});
    if (readTable) call(w, {{"action", "read"}, {"file", "2"}, {"first", 1}, {"count", 200}});
    submit(w, "units", {{"id", "mm"}, {"length", "mm"}, {"force", "kN"}, {"mass", "kg"},
                        {"stress", "MPa"}, {"density_unit", "kg/m3"}, {"coordinates", "global_cartesian"}});
    finish(w, "units", 1);
}
void materialAndSection(Workflow& w) {
    submit(w, "materials", {{"id", "steel"}, {"context", "mm"}, {"E", 200000}, {"nu", .3}, {"density", 7850}});
    finish(w, "materials", 1);
    submit(w, "sections", {{"id", "s1"}, {"context", "mm"}, {"area", 100}, {"Iy", 10000}, {"Iz", 20000}, {"J", 30000}, {"thickness", 2}});
    finish(w, "sections", 1);
}
void rest(Workflow& w, bool beam = true, bool zeroLength = false) {
    O element{{"id", "e1"}, {"context", "mm"}, {"kind", beam ? "beam" : "cable"}, {"nodes", A{"n1", "n2"}}, {"material", "steel"}, {"section", "s1"}};
    if (beam) element.insert("local_y", A{0, 1, 0});
    else element.insert("pretension", 10);
    submit(w, "elements", element);
    finish(w, "elements", 1);
    materialAndSection(w);
    submit(w, "supports", {{"id", "support"}, {"context", "mm"}, {"node", "n1"}, {"fixed", A{true,true,true}},
                           {"rotations", A{beam,beam,beam}}, {"displacement", A{0,0,0}}, {"rotation", A{0,0,0}}});
    finish(w, "supports", 1);
    submit(w, "load_cases", {{"id", "lc1"}, {"name", "Load case 1"}});
    finish(w, "load_cases", 1);
    submit(w, "loads", {{"id", "p1"}, {"context", "mm"}, {"kind", "point"}, {"case", "lc1"}, {"target", "n2"}, {"value", A{0,0,-5}}});
    submit(w, "loads", {{"id", "q1"}, {"context", "mm"}, {"kind", "uniform_line"}, {"case", "lc1"}, {"target", "e1"}, {"value", A{0,0,-.001}}});
    finish(w, "loads", 2);
    if (zeroLength) {
        check(!ok(w.execute({{"action","finish"}, {"stage","review"}, {"expected_count",0}, {"note","reviewed"}})), "zero length cannot pass review");
    }
}
O readJson(const QString& path) {
    QFile file(path); file.open(QIODevice::ReadOnly);
    return QJsonDocument::fromJson(file.readAll()).object();
}
void run() {
    QTemporaryDir temp;
    check(temp.isValid(), "temporary directory exists");
    {
        const auto path=temp.filePath("large-line.txt");
        const auto original=QString(18000,QChar(0x8282)) + QStringLiteral(" HEADER_NODE ") + QString(19000,QChar('x'));
        write(path,original.toUtf8());
        Workflow large;call(large,{{"action","start"},{"path",path}});
        int first=1,offset=0,pages=0;
        QString restored;
        do {
            const auto page=call(large,{{"action","read"},{"file","1"},{"first",first},{"offset",offset},{"count",200}});
            check(QJsonDocument(page).toJson(QJsonDocument::Compact).size()<=10000,"import pages fit direct response budget in UTF-8 bytes");
            for(const auto& row:page.value("lines").toArray()) restored+=row.toObject().value("text").toString();
            first=page.value("next").toInt();offset=page.value("nextOffset").toInt();
            check(++pages<100,"long line cursor must advance");
            if(first) check(call(large,{{"action","status"}}).value("files").toArray()[0].toObject().value("readLines").toInt()==0,"partial long line cannot count as fully read");
        } while(first);
        check(restored==original && pages>1,"long source lines are read completely without dropping or duplicating characters");
        check(call(large,{{"action","status"}}).value("files").toArray()[0].toObject().value("readLines").toInt()==1,"full fragment coverage completes a line");
        const auto found=call(large,{{"action","search"},{"file","1"},{"text","HEADER_NODE"}});
        check(found.value("matches").toArray().size()==1,"literal content search locates sections without reading unrelated data");
        Workflow holes;call(holes,{{"action","start"},{"path",path}});
        call(holes,{{"action","read"},{"file","1"},{"first",1},{"offset",20000}});
        check(holes.snapshot().value("nextRead").toObject().value("offset").toInt()==0,"out-of-order fragments do not skip an unread prefix");
        check(holes.snapshot().value("files").toArray()[0].toObject().value("readLines").toInt()==0,"partial suffix is not full evidence");
        QFile::remove(path);
    }
    {
        const auto folder=temp.filePath("catalog");QDir().mkpath(folder);
        for(int i=0;i<100;++i) write(folder+QString("/source-%1.txt").arg(i,3,10,QChar('0')),"Sample\n");
        Workflow many;call(many,{{"action","start"},{"path",folder}});
        check(many.snapshot().value("files").toArray().size()==100,"local snapshot retains complete manifest");
        QSet<QString> ids;int offset=0,pages=0;
        do {
            const auto page=call(many,{{"action","status"},{"offset",offset},{"limit",50}});
            check(QJsonDocument(page).toJson(QJsonDocument::Compact).size()<12*1024,"manifest pages do not require generic cache indirection");
            for(const auto& file:page.value("files").toArray()) ids.insert(file.toObject().value("id").toString());
            offset=page.value("nextFilesOffset").toInt();check(++pages<30,"manifest cursor advances");
        } while(offset>=0);
        check(ids.size()==100,"paginated manifest covers every source exactly once");
    }
    const auto input = temp.path() + "/sources";
    QDir().mkpath(input);
    // Deliberately unrelated extensions: discovery depends on content, not a
    // software-name dispatch table. The workflow interpretation is supplied by
    // the test as the AI tool protocol, with authoritative source evidence.
    const QByteArray definition = "Fixture model. units=mm,kN,kg; E=200000 MPa; nu=.3; rho=7850 kg/m3\n"
        "A=100 mm2; Iy=10000; Iz=20000; J=30000 mm4; thickness=2 mm\n"
        "Beam e1 n1 n2 material steel section s1 local Y=(0,1,0)\n"
        "Cable variant pretension=10 kN. Supports n1 XYZ and beam rotations fixed.\n"
        "Load case lc1: node n2 (0,0,-5) kN; uniform e1 (0,0,-.001) kN/mm\n";
    write(input + "/1-definition.unknown", definition);
    write(input + "/2-nodes.s2k", "id,x,y,z,name\n1,0,0,0,\"origin, A\"\n2,1000,0,0,B\n");
    {
        Workflow single;
        const auto selected = input + "/2-nodes.s2k";
        const auto state = call(single, {{"action","start"},{"path",selected}});
        check(state.value("inputKind") == "file" && state.value("inputPath") == QFileInfo(selected).canonicalFilePath(), "single-file identity is not replaced by parent directory");
        const auto files = state.value("files").toArray();
        check(files.size() == 1 && files[0].toObject().value("path") == "2-nodes.s2k", "single file excludes sibling definitions");
        check(!ok(single.execute({{"action","read"},{"file","2"}})), "cannot read a sibling by file ID");
        check(!ok(single.execute({{"action","read"},{"file","../1-definition.unknown"}})), "cannot bypass manifest with a path");
        check(call(single, {{"action","read"},{"file","1"}}).value("lines").toArray()[0].toObject().value("text") == "id,x,y,z,name", "selected file contents are read");
        O model{{"stale", true}};
        check(!ok(single.prepareProject(&model)) && model.isEmpty(), "incomplete workflow cannot prepare a new project");
        QDir().mkpath(input + "/nested/deeper");
        write(input + "/nested/deeper/3-loads.apdl", "F,2,FZ,-5\n");
        Workflow folder;
        const auto directory = call(folder, {{"action","start"},{"path",input}});
        check(directory.value("inputKind") == "folder" && directory.value("files").toArray().size() == 3, "folder includes files recursively regardless of extension");
        check(directory.value("files").toArray()[2].toObject().value("path") == "nested/deeper/3-loads.apdl", "nested provenance retains relative path");
        check(call(single, {{"action","status"}}).value("files").toArray().size() == 1, "single-file snapshot is not widened by files in parent");
        QFile::remove(input + "/nested/deeper/3-loads.apdl");
    }
    Workflow w;
    setup(w, input);
    const O fields{{"id", O{{"column",0},{"type","string"},{"prefix","n"}}}, {"context", O{{"constant","mm"}}},
                   {"xyz", A{O{{"column",1},{"type","number"}}, O{{"column",2},{"type","number"}}, O{{"column",3},{"type","number"}}}},
                   {"name", O{{"column",4},{"type","string"}}}};
    call(w, {{"action","map_table"},{"stage","nodes"},{"file","2"},{"first",2},{"last",3},{"delimiter",","},{"fields",fields}});
    const auto readNodes = call(w, {{"action","inspect"},{"stage","nodes"}}).value("records").toArray();
    check(readNodes.size() == 2 && readNodes[0].toObject().value("name").toString() == "origin, A", "CSV quoting and dynamic mapping");
    check(readNodes[1].toObject().value("evidence").toArray()[0].toObject().value("first").toInt() == 3, "program-generated source evidence");
    check(!ok(w.execute({{"action","submit"},{"stage","nodes"},{"records",A{node("n3",2000),node("n1",0)}}})), "duplicate IDs reject whole batch");
    check(call(w, {{"action","inspect"},{"stage","nodes"}}).value("total").toInt() == 2, "atomic failure retains previous batch only");
    O unknown = node("n3",2000); unknown.insert("guessedProperty",1);
    check(!ok(w.execute({{"action","submit"},{"stage","nodes"},{"records",A{unknown}}})), "unknown fields rejected");
    O fakeEvidence = node("n3",2000); fakeEvidence.insert("evidence",evidence("1",999,999));
    check(!ok(w.execute({{"action","submit"},{"stage","nodes"},{"records",A{fakeEvidence}}})), "fabricated evidence range rejected");
    check(!ok(w.execute({{"action","finish"},{"stage","nodes"},{"expected_count",3},{"note","checked"}})), "count mismatch blocks completion");
    finish(w, "nodes", 2);
    rest(w);
    submit(w, "review", {{"id","unsupported"},{"severity","error"},{"message","Unresolved load combination"}});
    check(!ok(w.execute({{"action","finish"},{"stage","review"},{"expected_count",1},{"note","checked"}})), "review error blocks export");
    call(w, {{"action","rewind"},{"stage","review"}});
    finish(w, "review", 0);
    const auto output = temp.path() + "/beam.cgcs";
    call(w, {{"action","export"},{"path",output}});
    const auto model = readJson(output);
    O prepared;
    check(ok(w.prepareProject(&prepared)) && prepared == model, "new project uses the same validated model as native export without a path");
    const auto integrationOutput=qEnvironmentVariable("AI_IMPORT_TEST_OUTPUT");
    if(!integrationOutput.isEmpty()) write(integrationOutput,QJsonDocument(model).toJson());
    const auto beam = model.value("beamElements").toArray()[0].toObject();
    check(beam.value("referenceEnd").toArray()[0].toDouble() == 1, "mm to m");
    check(beam.value("elasticModulus").toDouble() == 2e11, "MPa to Pa");
    check(std::abs(beam.value("area").toDouble() - 1e-4) < 1e-16, "area uses square length scale");
    check(std::abs(beam.value("inertiaY").toDouble() - 1e-8) < 1e-20, "inertia uses fourth power length scale");
    check(beam.value("density").toDouble() == 7850, "density independent explicit unit");
    check(model.value("loads").toArray()[0].toObject().value("force").toArray()[2].toDouble() == -5000, "kN to N");
    check(model.value("lineLoads").toArray()[0].toObject().value("load").toArray()[2].toDouble() == -1000, "line load dimensions");
    check(model.value("generalizedNodes").toArray()[0].toObject().value("rotationalDofsEnabled").toBool(), "beam nodes retain rotation DOFs");
    check(model.value("importAudit").toObject().value("idMap").toObject().value("nodes").toObject().value("n2").toInt() == 2, "source to native ID audit");
    check(!ok(w.execute({{"action","export"},{"path",output}})), "no overwrite");
    write(input + "/1-definition.unknown", definition + "changed");
    check(!ok(w.prepareProject(&prepared)) && prepared.isEmpty(), "source changes block new project creation and clear stale model");
    check(!ok(w.execute({{"action","export"},{"path",temp.path()+"/stale.cgcs"}})), "changed source blocks stale conversion");
    write(input + "/1-definition.unknown", definition);
    call(w, {{"action","rewind"},{"stage","nodes"}});
    check(call(w, {{"action","inspect"},{"stage","elements"}}).value("total").toInt() == 0, "rewind invalidates dependents");
    check(!ok(w.execute({{"action","export"},{"path",temp.path()+"/rewound.cgcs"}})), "rewind invalidates readiness");

    Workflow cable;
    setup(cable, input);
    submit(cable,"nodes",node("n1",0)); submit(cable,"nodes",node("n2",1000)); finish(cable,"nodes",2);
    rest(cable,false); finish(cable,"review",0);
    const auto cablePath = temp.path()+"/cable.cgcs";
    call(cable, {{"action","export"},{"path",cablePath}});
    const auto cableElement = readJson(cablePath).value("elements").toArray()[0].toObject();
    check(std::abs(cableElement.value("restLength").toDouble() - 1.0/(1+10000.0/20000000.0)) < 1e-12, "pretension to rest length conversion");

    Workflow zero;
    setup(zero,input);
    submit(zero,"nodes",node("n1",0)); submit(zero,"nodes",node("n2",0)); finish(zero,"nodes",2);
    rest(zero,true,true);

    Workflow unread;
    // Unit context now reads a small header automatically. Keep relevant data
    // beyond that header so this still exercises the completeness guard.
    const auto unreadInput = temp.path()+"/unread"; QDir().mkpath(unreadInput);
    write(unreadInput+"/1-definition.txt",definition);
    write(unreadInput+"/2-nodes.csv","id,x,y,z,name\n1,0,0,0,A\n2,1000,0,0,B\n\n\nremaining relevant source\n");
    setup(unread,unreadInput,false);
    submit(unread,"nodes",node("n1",0)); submit(unread,"nodes",node("n2",1000)); finish(unread,"nodes",2);
    rest(unread);
    check(!ok(unread.execute({{"action","finish"},{"stage","review"},{"expected_count",0},{"note","checked"}})), "unread relevant source blocks completeness");

    const auto binaryDir = temp.path()+"/binary"; QDir().mkpath(binaryDir);
    write(binaryDir+"/native.sdb",QByteArray::fromHex("d0cf11e0a1b11ae10000"));
    Workflow binary;
    const auto b = call(binary, {{"action","start"},{"path",binaryDir}});
    check(!b.value("files").toArray()[0].toObject().value("problem").toString().isEmpty(),"binary explicitly reported");
    check(!ok(binary.execute({{"action","read"},{"file","1"}})),"binary not hallucinated as text");
    submit(binary,"sources",{{"id","1"},{"disposition","blocked"},{"reason","Required native file needs decoder"}});
    check(!ok(binary.execute({{"action","finish"},{"stage","sources"},{"expected_count",1},{"note","checked"}})),"unreadable required source blocks workflow");

    const auto invalidDir = temp.path()+"/invalid"; QDir().mkpath(invalidDir);
    write(invalidDir+"/1-definition.txt",definition);
    write(invalidDir+"/2-nodes.csv","id,x,y,z,name\n1,0,0,0,A\n2,not-a-number,0,0,B\n");
    Workflow invalid;
    setup(invalid,invalidDir);
    check(!ok(invalid.execute({{"action","map_table"},{"stage","nodes"},{"file","2"},{"first",2},{"last",3},{"delimiter",","},{"fields",fields}})),"bad table value rejects batch");
    check(call(invalid,{{"action","inspect"},{"stage","nodes"}}).value("total").toInt() == 0,"no valid prefix silently imported on bad row");

    const auto utfDir = temp.path()+"/utf"; QDir().mkpath(utfDir);
    write(utfDir+"/utf16.dat",QByteArray::fromHex("fffe31002c0030000d000a00"));
    Workflow utf;
    const auto utfState=call(utf,{{"action","start"},{"path",utfDir}});
    check(utfState.value("files").toArray()[0].toObject().value("encoding").toString()=="UTF-16LE","UTF-16 BOM detected");
    check(call(utf,{{"action","read"},{"file","1"}}).value("lines").toArray()[0].toObject().value("text").toString()=="1,0","UTF-16 and CRLF decoded");
    const auto gbDir=temp.path()+"/gb"; QDir().mkpath(gbDir);
    write(gbDir+"/table.mgt",QByteArray::fromHex("b5e3bac52c582c592c5a0a312c302c302c300a"));
    Workflow gb;
    const auto gbState=call(gb,{{"action","start"},{"path",gbDir}});
    check(gbState.value("files").toArray()[0].toObject().value("problem").toString().isEmpty(),"Chinese GB18030 export readable");
    check(call(gb,{{"action","read"},{"file","1"}}).value("lines").toArray()[0].toObject().value("text").toString()==QStringLiteral("点号,X,Y,Z"),"GB18030 Chinese header preserved");
    const auto brokenDir=temp.path()+"/broken"; QDir().mkpath(brokenDir);
    write(brokenDir+"/truncated.txt",QByteArray::fromHex("fffe31002c"));
    Workflow broken;
    check(!call(broken,{{"action","start"},{"path",brokenDir}}).value("files").toArray()[0].toObject().value("problem").toString().isEmpty(),"truncated UTF-16 rejected instead of dropping final byte");

    Workflow confirmation;
    call(confirmation,{{"action","start"},{"path",input}});
    call(confirmation,{{"action","read"},{"file","2"},{"first",1},{"count",4}});
    const O question{{"action","ask"},{"id","node_length_unit"},
        {"question",QStringLiteral("节点坐标表中的 1000，是毫米还是米？")},
        {"reason",QStringLiteral("这个表没有标明长度单位。单位的选择会影响模型尺寸，需要你确认后继续。")},
        {"choices",A{O{{"label",QStringLiteral("毫米（mm）")},{"description",QStringLiteral("节点 2 的 X 坐标将换算为 1 米。")}},
                      O{{"label",QStringLiteral("米（m）")},{"description",QStringLiteral("节点 2 的 X 坐标保持为 1000 米。")}}}},
        {"evidence",evidence("2",1,3)}};
    const auto q=call(confirmation,question);
    check(!ok(confirmation.prepareProject(&prepared)), "pending confirmation prevents new project creation");
    check(q.value("requestUi").toBool(),"uncertainty requests actual UI");
    check(!ok(confirmation.execute({{"action","submit"},{"stage","sources"},{"records",A{O{{"id","1"},{"disposition","use"},{"reason","data"}}}}})),"pending question blocks progress");
    check(!ok(confirmation.execute({{"action","confirm"},{"id","node_length_unit"},{"answer","mm"}})),"AI cannot forge UI confirmation action");
    AiImportQuestionDialog dialog(q.value("confirmation").toObject());
    auto* confirmButton=dialog.findChild<QPushButton*>(QStringLiteral("confirmAnswer"));
    check(confirmButton && !confirmButton->isEnabled() && dialog.answer().isEmpty(),"dialog has no implicit default answer");
    dialog.show(); QApplication::processEvents();
    if(!snapshotPath.isEmpty()) check(dialog.grab().save(snapshotPath),"dialog preview saved");
    dialog.findChild<QRadioButton*>(QStringLiteral("choice_0"))->click();
    check(confirmButton->isEnabled() && dialog.answer()==QStringLiteral("毫米（mm）"),"radio selection enables confirmation");
    dialog.findChild<QPlainTextEdit*>(QStringLiteral("customAnswer"))->setPlainText(QStringLiteral("坐标是 cm，弹性模量是 MPa。"));
    check(dialog.answer()==QStringLiteral("坐标是 cm，弹性模量是 MPa。"),"custom answer overrides option only after user entry");
    dialog.findChild<QPushButton*>(QStringLiteral("deferAnswer"))->click();
    check(dialog.result()==QDialog::Rejected,"defer does not accept selected answer");
    const auto deferred=confirmation.recordUserAnswer("node_length_unit",dialog.answer(),false);
    check(!ok(deferred) && deferred.value("data").toObject().value("stopReason")=="awaiting_user","cancel records pause without assuming approval");
    check(!ok(confirmation.execute({{"action","finish"},{"stage","sources"},{"expected_count",0},{"note","done"}})),"deferred confirmation remains blocking");
    call(confirmation,question);
    const auto approved=confirmation.recordUserAnswer("node_length_unit",QStringLiteral("毫米（mm）"),true);
    check(ok(approved),"explicit user answer accepted");
    check(!call(confirmation,question).value("requestUi").toBool(),"confirmed question is reused without repeated popup");
    check(call(confirmation,{{"action","status"}}).value("questions").toArray()[0].toObject().value("answer").toString()==QStringLiteral("毫米（mm）"),"raw user answer retained in audit");
}
int main(int argc, char** argv) {
    QApplication app(argc,argv);
    if(qEnvironmentVariable("QT_QPA_PLATFORM")=="offscreen") {
        // The offscreen platform has no Windows font database/fallback. Load a
        // real font for visual QA; production inherits the application's font.
        std::cout << "Offscreen fonts before load: " << QFontDatabase::families().size() << '\n';
        const int fontId=QFontDatabase::addApplicationFont(QStringLiteral("C:/Windows/Fonts/msyh.ttc"));
        const auto families=QFontDatabase::applicationFontFamilies(fontId);
        if(!families.isEmpty()) app.setFont(QFont(families.first(),10));
        check(QFontMetrics(app.font()).inFont(QChar(0x4e2d)),"Chinese glyph available for visual QA");
    }
    if(app.arguments().size()==3 && app.arguments()[1]=="--snapshot") snapshotPath=app.arguments()[2];
    try { run(); std::cout << "PASS: " << checks << " workflow assertions\n"; return 0; }
    catch (const std::exception& e) { std::cerr << "FAIL after " << checks << " checks: " << e.what() << '\n'; return 1; }
}
