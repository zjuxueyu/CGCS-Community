#include "io/AnsysApdlFileService.h"

#include "analysis/MembraneMaterial.h"
#include "model/MembraneMesher.h"
#include "model/SectionTorsion.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QHash>
#include <QJsonObject>
#include <QRegularExpression>
#include <QSet>
#include <QStringList>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace {

using Vec3 = gt::math::Vector3;

constexpr double kPi = std::numbers::pi;
constexpr double kDegToRad = kPi / 180.0;
constexpr long long kMaxExecutedStatements = 50000000;
constexpr int kMaxMacroDepth = 64;
constexpr int kMaxListedIssues = 30;
const double kUnknown = std::numeric_limits<double>::quiet_NaN();

// ---------------------------------------------------------------------------------------------
// Errors. ApdlError skips the offending statement, ResultsDependentError marks values that only
// exist after SOLVE, FatalApdlError aborts the import (missing input file, broken block nesting).

class ApdlError : public std::runtime_error {
public:
    explicit ApdlError(const QString& message) : std::runtime_error(message.toStdString()) {}
    QString message() const { return QString::fromStdString(what()); }
};

class ResultsDependentError : public ApdlError {
public:
    using ApdlError::ApdlError;
};

class FatalApdlError : public ApdlError {
public:
    using ApdlError::ApdlError;
};

// ---------------------------------------------------------------------------------------------
// Text helpers

std::optional<QString> readTextFile(const QString& filePath, QString* errorMessage) {
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("无法打开文件 %1：%2").arg(filePath, file.errorString());
        }
        return std::nullopt;
    }
    const QByteArray data = file.readAll();
    QString text = QString::fromUtf8(data);
    if (text.contains(QChar::ReplacementCharacter)) {
        text = QString::fromLocal8Bit(data);
    }
    if (text.startsWith(QChar(0xFEFF))) {
        text.remove(0, 1);
    }
    return text;
}

QStringList physicalLines(const QString& text) {
    QStringList lines = text.split(QLatin1Char('\n'));
    for (QString& line : lines) {
        if (line.endsWith(QLatin1Char('\r'))) {
            line.chop(1);
        }
    }
    return lines;
}

QString stripApdlComment(const QString& line) {
    bool quoted = false;
    for (qsizetype i = 0; i < line.size(); ++i) {
        const QChar ch = line.at(i);
        if (ch == QLatin1Char('\'')) {
            quoted = !quoted;
        } else if (ch == QLatin1Char('!') && !quoted) {
            return line.left(i);
        }
    }
    return line;
}

QStringList splitOutsideQuotes(const QString& line, QChar separator) {
    QStringList parts;
    QString current;
    bool quoted = false;
    for (QChar ch : line) {
        if (ch == QLatin1Char('\'')) {
            quoted = !quoted;
        }
        if (ch == separator && !quoted) {
            parts.push_back(current);
            current.clear();
            continue;
        }
        current.push_back(ch);
    }
    parts.push_back(current);
    return parts;
}

// Splits on separators that are outside quotes and parentheses (array subscripts keep commas).
QStringList splitTopLevel(const QString& text, QChar separator) {
    QStringList parts;
    QString current;
    bool quoted = false;
    int depth = 0;
    for (QChar ch : text) {
        if (ch == QLatin1Char('\'')) {
            quoted = !quoted;
        } else if (!quoted) {
            if (ch == QLatin1Char('(')) {
                ++depth;
            } else if (ch == QLatin1Char(')')) {
                depth = std::max(0, depth - 1);
            } else if (ch == separator && depth == 0) {
                parts.push_back(current);
                current.clear();
                continue;
            }
        }
        current.push_back(ch);
    }
    parts.push_back(current);
    return parts;
}

qsizetype indexOfTopLevel(const QString& text, QChar target) {
    bool quoted = false;
    int depth = 0;
    for (qsizetype i = 0; i < text.size(); ++i) {
        const QChar ch = text.at(i);
        if (ch == QLatin1Char('\'')) {
            quoted = !quoted;
        } else if (!quoted) {
            if (ch == QLatin1Char('(')) {
                ++depth;
            } else if (ch == QLatin1Char(')')) {
                depth = std::max(0, depth - 1);
            } else if (ch == target && depth == 0) {
                return i;
            }
        }
    }
    return -1;
}

QString unquote(const QString& text) {
    QString trimmed = text.trimmed();
    if (trimmed.size() >= 2
        && ((trimmed.startsWith(QLatin1Char('\'')) && trimmed.endsWith(QLatin1Char('\'')))
            || (trimmed.startsWith(QLatin1Char('"')) && trimmed.endsWith(QLatin1Char('"'))))) {
        trimmed = trimmed.mid(1, trimmed.size() - 2);
    }
    return trimmed;
}

bool isIdentifier(const QString& text) {
    static const QRegularExpression re(QStringLiteral("^[A-Za-z_][A-Za-z0-9_]*$"));
    return re.match(text).hasMatch();
}

QString formatNumber(double value) {
    if (std::isfinite(value) && std::abs(value) < 1.0e15 && value == std::floor(value)) {
        return QString::number(static_cast<qint64>(value));
    }
    return QString::number(value, 'g', 12);
}

int nearestInt(double value) {
    if (!std::isfinite(value) || std::abs(value) > 2.0e9) {
        throw ApdlError(QStringLiteral("数值 %1 不能作为编号").arg(value));
    }
    return static_cast<int>(std::llround(value));
}

QString leadingCommand(const QString& text) {
    const QString trimmed = text.trimmed();
    qsizetype end = 0;
    while (end < trimmed.size() && trimmed.at(end) != QLatin1Char(',') && !trimmed.at(end).isSpace()) {
        ++end;
    }
    return trimmed.left(end).toUpper();
}

// ---------------------------------------------------------------------------------------------
// Fortran edit descriptors for *VREAD and the CDWRITE blocks (NBLOCK/EBLOCK/RLBLOCK/CMBLOCK).

struct FortranItem {
    enum class Kind { Real, Integer, Alpha, Skip, NewRecord };
    Kind kind = Kind::Real;
    int width = 0;
    int decimals = 0;
};

class FortranFormatParser {
public:
    explicit FortranFormatParser(const QString& text) : s_(text.trimmed().toUpper()) {}

    std::vector<FortranItem> parse() {
        pos_ = 0;
        skipSpaces();
        if (pos_ >= s_.size() || s_.at(pos_) != QLatin1Char('(')) {
            throw ApdlError(QStringLiteral("Fortran 格式行必须以 '(' 开始：%1").arg(s_));
        }
        ++pos_;
        std::vector<FortranItem> items = parseList();
        expect(QLatin1Char(')'));
        return items;
    }

private:
    std::vector<FortranItem> parseList() {
        std::vector<FortranItem> items;
        while (true) {
            skipSeparators();
            if (pos_ >= s_.size()) {
                throw ApdlError(QStringLiteral("Fortran 格式行缺少 ')'：%1").arg(s_));
            }
            if (s_.at(pos_) == QLatin1Char(')')) {
                return items;
            }
            const int repeat = std::max(1, readInt(1));
            skipSpaces();
            if (pos_ >= s_.size()) {
                throw ApdlError(QStringLiteral("Fortran 格式行不完整：%1").arg(s_));
            }
            const QChar ch = s_.at(pos_);
            if (ch == QLatin1Char('(')) {
                ++pos_;
                const std::vector<FortranItem> group = parseList();
                expect(QLatin1Char(')'));
                for (int r = 0; r < repeat; ++r) {
                    items.insert(items.end(), group.begin(), group.end());
                }
                continue;
            }
            if (ch == QLatin1Char('/')) {
                ++pos_;
                for (int r = 0; r < repeat; ++r) {
                    items.push_back({FortranItem::Kind::NewRecord, 0, 0});
                }
                continue;
            }
            if (ch == QLatin1Char('X')) {
                ++pos_;
                items.push_back({FortranItem::Kind::Skip, repeat, 0});
                continue;
            }
            if (ch == QLatin1Char('P')) {
                ++pos_;  // kP scale factor; input values carrying exponents are unaffected
                continue;
            }
            if (ch == QLatin1Char('\'') || ch == QLatin1Char('"')) {
                const qsizetype end = s_.indexOf(ch, pos_ + 1);
                if (end < 0) {
                    throw ApdlError(QStringLiteral("Fortran 格式行引号不配对：%1").arg(s_));
                }
                items.push_back({FortranItem::Kind::Skip, static_cast<int>(end - pos_ - 1), 0});
                pos_ = end + 1;
                continue;
            }
            QString letters;
            while (pos_ < s_.size() && s_.at(pos_).isLetter()) {
                letters.push_back(s_.at(pos_++));
                if (letters == QStringLiteral("ES") || letters == QStringLiteral("EN")
                    || letters == QStringLiteral("TR") || letters == QStringLiteral("TL")) {
                    break;
                }
                if (letters.size() == 1 && letters != QStringLiteral("E") && letters != QStringLiteral("T")) {
                    break;
                }
                if (letters == QStringLiteral("E") || letters == QStringLiteral("T")) {
                    if (pos_ < s_.size() && (s_.at(pos_) == QLatin1Char('S') || s_.at(pos_) == QLatin1Char('N')
                                             || s_.at(pos_) == QLatin1Char('R') || s_.at(pos_) == QLatin1Char('L'))) {
                        continue;
                    }
                    break;
                }
            }
            if (letters == QStringLiteral("TR")) {
                items.push_back({FortranItem::Kind::Skip, readInt(1), 0});
                continue;
            }
            if (letters == QStringLiteral("T") || letters == QStringLiteral("TL")) {
                throw ApdlError(QStringLiteral("不支持 Fortran 定位描述符 %1：%2").arg(letters, s_));
            }
            FortranItem item;
            item.width = readInt(0);
            if (pos_ < s_.size() && s_.at(pos_) == QLatin1Char('.')) {
                ++pos_;
                item.decimals = readInt(0);
            }
            if (letters != QStringLiteral("A") && pos_ < s_.size() && s_.at(pos_) == QLatin1Char('E')) {
                ++pos_;
                readInt(0);
            }
            if (letters == QStringLiteral("F") || letters == QStringLiteral("E") || letters == QStringLiteral("ES")
                || letters == QStringLiteral("EN") || letters == QStringLiteral("D") || letters == QStringLiteral("G")) {
                item.kind = FortranItem::Kind::Real;
            } else if (letters == QStringLiteral("I")) {
                item.kind = FortranItem::Kind::Integer;
            } else if (letters == QStringLiteral("A")) {
                item.kind = FortranItem::Kind::Alpha;
                if (item.width <= 0) {
                    item.width = 8;
                }
            } else {
                throw ApdlError(QStringLiteral("不支持的 Fortran 描述符“%1”：%2").arg(letters, s_));
            }
            for (int r = 0; r < repeat; ++r) {
                items.push_back(item);
            }
        }
    }

    int readInt(int fallback) {
        const qsizetype start = pos_;
        while (pos_ < s_.size() && s_.at(pos_).isDigit()) {
            ++pos_;
        }
        if (pos_ == start) {
            return fallback;
        }
        return s_.mid(start, pos_ - start).toInt();
    }

    void skipSpaces() {
        while (pos_ < s_.size() && s_.at(pos_).isSpace()) {
            ++pos_;
        }
    }

    void skipSeparators() {
        while (pos_ < s_.size() && (s_.at(pos_).isSpace() || s_.at(pos_) == QLatin1Char(','))) {
            ++pos_;
        }
    }

    void expect(QChar ch) {
        skipSpaces();
        if (pos_ >= s_.size() || s_.at(pos_) != ch) {
            throw ApdlError(QStringLiteral("Fortran 格式行缺少 '%1'：%2").arg(ch).arg(s_));
        }
        ++pos_;
    }

    QString s_;
    qsizetype pos_ = 0;
};

// Fortran input field: a comma inside the field terminates it early (ANSYS relies on this when
// *VREAD formats are applied to comma separated tables).
QString takeFortranField(const QString& record, qsizetype* pos, int width) {
    if (*pos >= record.size()) {
        *pos += std::max(1, width);
        return QString();
    }
    QString field = width > 0 ? record.mid(*pos, width) : record.mid(*pos);
    const qsizetype comma = field.indexOf(QLatin1Char(','));
    if (comma >= 0) {
        field = field.left(comma);
        *pos += comma + 1;
    } else {
        *pos += width > 0 ? width : field.size();
    }
    return field;
}

std::optional<double> parseFortranNumber(QString field, int decimals, bool integer) {
    field.remove(QLatin1Char(' '));
    field.remove(QLatin1Char('\t'));
    if (field.isEmpty()) {
        return std::nullopt;
    }
    field = field.toUpper();
    field.replace(QLatin1Char('D'), QLatin1Char('E'));
    if (!field.contains(QLatin1Char('E'))) {
        for (qsizetype i = 1; i < field.size(); ++i) {
            if ((field.at(i) == QLatin1Char('+') || field.at(i) == QLatin1Char('-'))
                && field.at(i - 1) != QLatin1Char('E')) {
                field.insert(i, QLatin1Char('E'));
                break;
            }
        }
    }
    bool ok = false;
    if (!integer && decimals > 0 && !field.contains(QLatin1Char('.'))) {
        const qsizetype e = field.indexOf(QLatin1Char('E'));
        const QString mantissa = e >= 0 ? field.left(e) : field;
        double value = mantissa.toDouble(&ok);
        if (!ok) {
            throw ApdlError(QStringLiteral("无法按 Fortran 格式读取数值“%1”").arg(field));
        }
        value /= std::pow(10.0, decimals);
        if (e >= 0) {
            const int exponent = field.mid(e + 1).toInt(&ok);
            if (!ok) {
                throw ApdlError(QStringLiteral("无法按 Fortran 格式读取数值“%1”").arg(field));
            }
            value *= std::pow(10.0, exponent);
        }
        return value;
    }
    const double value = field.toDouble(&ok);
    if (!ok || !std::isfinite(value)) {
        throw ApdlError(QStringLiteral("无法按 Fortran 格式读取数值“%1”").arg(field));
    }
    return value;
}

// Numeric fields of one record in format order; missing or blank fields are nullopt.
std::vector<std::optional<double>> readFortranRecord(const QString& record,
                                                     const std::vector<FortranItem>& items) {
    std::vector<std::optional<double>> values;
    qsizetype pos = 0;
    for (const FortranItem& item : items) {
        switch (item.kind) {
        case FortranItem::Kind::Skip:
        case FortranItem::Kind::Alpha:
            pos += item.width;
            break;
        case FortranItem::Kind::NewRecord:
            return values;
        case FortranItem::Kind::Real:
        case FortranItem::Kind::Integer:
            values.push_back(parseFortranNumber(takeFortranField(record, &pos, item.width),
                                                item.decimals,
                                                item.kind == FortranItem::Kind::Integer));
            break;
        }
    }
    return values;
}

// ---------------------------------------------------------------------------------------------
// Expression evaluation

struct EvalValue {
    bool isText = false;
    double number = 0.0;
    QString text;
};

EvalValue numberValue(double value) {
    EvalValue result;
    result.number = value;
    return result;
}

EvalValue textValue(const QString& text) {
    EvalValue result;
    result.isText = true;
    result.text = text;
    return result;
}

class ExpressionHost {
public:
    virtual ~ExpressionHost() = default;
    virtual EvalValue variable(const QString& upperName) = 0;
    virtual EvalValue call(const QString& upperName, const std::vector<EvalValue>& args) = 0;
};

class ExpressionParser {
public:
    ExpressionParser(ExpressionHost& host, const QString& text) : host_(host), s_(text) {}

    EvalValue parse() {
        EvalValue value = parseAdditive();
        skipSpaces();
        if (pos_ < s_.size()) {
            throw ApdlError(QStringLiteral("无法解析表达式“%1”").arg(s_));
        }
        return value;
    }

private:
    double numeric(const EvalValue& value) const {
        if (value.isText) {
            throw ApdlError(QStringLiteral("表达式“%1”中的字符串不能参与数值运算").arg(s_));
        }
        return value.number;
    }

    EvalValue parseAdditive() {
        EvalValue left = parseMultiplicative();
        while (true) {
            skipSpaces();
            if (pos_ >= s_.size()) {
                return left;
            }
            const QChar op = s_.at(pos_);
            if (op != QLatin1Char('+') && op != QLatin1Char('-')) {
                return left;
            }
            ++pos_;
            const EvalValue right = parseMultiplicative();
            left = numberValue(op == QLatin1Char('+') ? numeric(left) + numeric(right)
                                                     : numeric(left) - numeric(right));
        }
    }

    EvalValue parseMultiplicative() {
        EvalValue left = parseUnary();
        while (true) {
            skipSpaces();
            if (pos_ >= s_.size()) {
                return left;
            }
            const QChar op = s_.at(pos_);
            if (op != QLatin1Char('*') && op != QLatin1Char('/')) {
                return left;
            }
            if (op == QLatin1Char('*') && pos_ + 1 < s_.size() && s_.at(pos_ + 1) == QLatin1Char('*')) {
                return left;
            }
            ++pos_;
            const EvalValue right = parseUnary();
            if (op == QLatin1Char('*')) {
                left = numberValue(numeric(left) * numeric(right));
            } else {
                const double divisor = numeric(right);
                if (divisor == 0.0 && !std::isnan(numeric(left))) {
                    throw ApdlError(QStringLiteral("表达式“%1”除以零").arg(s_));
                }
                left = numberValue(numeric(left) / divisor);
            }
        }
    }

    EvalValue parseUnary() {
        skipSpaces();
        if (pos_ < s_.size() && (s_.at(pos_) == QLatin1Char('-') || s_.at(pos_) == QLatin1Char('+'))) {
            const bool negative = s_.at(pos_) == QLatin1Char('-');
            ++pos_;
            const EvalValue value = parseUnary();
            return numberValue(negative ? -numeric(value) : numeric(value));
        }
        return parsePower();
    }

    EvalValue parsePower() {
        const EvalValue base = parsePrimary();
        skipSpaces();
        if (pos_ + 1 < s_.size() && s_.at(pos_) == QLatin1Char('*') && s_.at(pos_ + 1) == QLatin1Char('*')) {
            pos_ += 2;
            const EvalValue exponent = parseUnary();
            const double b = numeric(base);
            const double e = numeric(exponent);
            const double result = std::pow(b, e);
            if (!std::isfinite(result) && std::isfinite(b) && std::isfinite(e)) {
                throw ApdlError(QStringLiteral("表达式“%1”的乘方结果无效").arg(s_));
            }
            return numberValue(result);
        }
        return base;
    }

    EvalValue parsePrimary() {
        skipSpaces();
        if (pos_ >= s_.size()) {
            throw ApdlError(QStringLiteral("表达式“%1”不完整").arg(s_));
        }
        const QChar ch = s_.at(pos_);
        if (ch == QLatin1Char('(')) {
            ++pos_;
            const EvalValue value = parseAdditive();
            expect(QLatin1Char(')'));
            return value;
        }
        if (ch == QLatin1Char('\'')) {
            const qsizetype end = s_.indexOf(QLatin1Char('\''), pos_ + 1);
            if (end < 0) {
                throw ApdlError(QStringLiteral("表达式“%1”引号不配对").arg(s_));
            }
            const EvalValue value = textValue(s_.mid(pos_ + 1, end - pos_ - 1));
            pos_ = end + 1;
            return value;
        }
        if (ch.isDigit() || ch == QLatin1Char('.')) {
            return numberValue(parseNumberLiteral());
        }
        if (ch.isLetter() || ch == QLatin1Char('_')) {
            const qsizetype start = pos_;
            while (pos_ < s_.size() && (s_.at(pos_).isLetterOrNumber() || s_.at(pos_) == QLatin1Char('_'))) {
                ++pos_;
            }
            const QString name = s_.mid(start, pos_ - start).toUpper();
            skipSpaces();
            if (pos_ < s_.size() && s_.at(pos_) == QLatin1Char('(')) {
                ++pos_;
                std::vector<EvalValue> args;
                skipSpaces();
                if (pos_ < s_.size() && s_.at(pos_) == QLatin1Char(')')) {
                    ++pos_;
                } else {
                    while (true) {
                        args.push_back(parseAdditive());
                        skipSpaces();
                        if (pos_ < s_.size() && s_.at(pos_) == QLatin1Char(',')) {
                            ++pos_;
                            continue;
                        }
                        expect(QLatin1Char(')'));
                        break;
                    }
                }
                return host_.call(name, args);
            }
            return host_.variable(name);
        }
        throw ApdlError(QStringLiteral("无法解析表达式“%1”").arg(s_));
    }

    double parseNumberLiteral() {
        const qsizetype start = pos_;
        while (pos_ < s_.size() && s_.at(pos_).isDigit()) {
            ++pos_;
        }
        if (pos_ < s_.size() && s_.at(pos_) == QLatin1Char('.')) {
            ++pos_;
            while (pos_ < s_.size() && s_.at(pos_).isDigit()) {
                ++pos_;
            }
        }
        if (pos_ < s_.size()) {
            const QChar e = s_.at(pos_).toUpper();
            if (e == QLatin1Char('E') || e == QLatin1Char('D')) {
                qsizetype p = pos_ + 1;
                if (p < s_.size() && (s_.at(p) == QLatin1Char('+') || s_.at(p) == QLatin1Char('-'))) {
                    ++p;
                }
                if (p < s_.size() && s_.at(p).isDigit()) {
                    pos_ = p;
                    while (pos_ < s_.size() && s_.at(pos_).isDigit()) {
                        ++pos_;
                    }
                }
            }
        }
        QString literal = s_.mid(start, pos_ - start);
        literal.replace(QLatin1Char('D'), QLatin1Char('E'));
        literal.replace(QLatin1Char('d'), QLatin1Char('E'));
        bool ok = false;
        const double value = literal.toDouble(&ok);
        if (!ok) {
            throw ApdlError(QStringLiteral("无法解析数值“%1”").arg(literal));
        }
        return value;
    }

    void skipSpaces() {
        while (pos_ < s_.size() && s_.at(pos_).isSpace()) {
            ++pos_;
        }
    }

    void expect(QChar ch) {
        skipSpaces();
        if (pos_ >= s_.size() || s_.at(pos_) != ch) {
            throw ApdlError(QStringLiteral("表达式“%1”缺少 '%2'").arg(s_).arg(ch));
        }
        ++pos_;
    }

    ExpressionHost& host_;
    QString s_;
    qsizetype pos_ = 0;
};

// ---------------------------------------------------------------------------------------------
// Program representation

struct Statement {
    QString text;  // comment-stripped, trimmed
    QString raw;   // untrimmed physical line (fixed-width data blocks)
    int file = 0;
    int line = 0;
};

struct Program {
    QString name;
    std::vector<Statement> statements;
    std::unordered_map<int, int> blockEnd;                  // *DO/*DOWHILE -> *ENDDO, *CREATE -> *END
    std::unordered_map<int, std::vector<int>> ifBranches;   // block *IF -> *ELSEIF/*ELSE..., *ENDIF last
    QHash<QString, int> labels;
};

bool isBlockIf(const QString& text) {
    const QStringList fields = splitTopLevel(text, QLatin1Char(','));
    const QString base1 = fields.value(4).trimmed().toUpper();
    if (base1 == QStringLiteral("THEN")) {
        return true;
    }
    if (base1 == QStringLiteral("AND") || base1 == QStringLiteral("OR") || base1 == QStringLiteral("XOR")) {
        return fields.value(8).trimmed().toUpper() == QStringLiteral("THEN");
    }
    return false;
}

enum class Flow { Normal, Cycle, Exit, Goto, EndFile, Stop };

// ---------------------------------------------------------------------------------------------
// Parameters

struct Param {
    enum class Kind { Number, Text, Array, TextArray };
    Kind kind = Kind::Number;
    double number = 0.0;
    QString text;
    std::array<int, 3> dims = {1, 1, 1};
    bool table = false;
    std::vector<double> numbers;
    std::vector<QString> texts;

    bool isArray() const { return kind == Kind::Array || kind == Kind::TextArray; }

    qsizetype offset(const std::array<int, 3>& index) const {
        const int base = table ? 0 : 1;
        qsizetype stride = 1;
        qsizetype result = 0;
        for (int d = 0; d < 3; ++d) {
            const int extent = dims[static_cast<std::size_t>(d)] + (table ? 1 : 0);
            const int local = index[static_cast<std::size_t>(d)] - base;
            if (local < 0 || local >= extent) {
                return -1;
            }
            result += static_cast<qsizetype>(local) * stride;
            stride *= extent;
        }
        return result;
    }
};

// ---------------------------------------------------------------------------------------------
// Database records (ANSYS numbering is kept as map keys)

enum class EntityKind { Node, Element, Keypoint, Line, Area };

struct Attr {
    int type = 1;
    int mat = 1;
    int real = 1;
    int esys = 0;
    int secnum = 1;
};

struct OptionalAttr {
    std::optional<int> mat;
    std::optional<int> real;
    std::optional<int> type;
    std::optional<int> esys;
    std::optional<int> secnum;

    Attr resolve(const Attr& current) const {
        Attr result = current;
        if (mat) result.mat = *mat;
        if (real) result.real = *real;
        if (type) result.type = *type;
        if (esys) result.esys = *esys;
        if (secnum) result.secnum = *secnum;
        return result;
    }
};

struct NodeRec {
    Vec3 x = Vec3::Zero();
    bool sel = true;
};

struct KpRec {
    Vec3 x = Vec3::Zero();
    bool sel = true;
    int node = 0;
    OptionalAttr katt;
};

struct LineRec {
    int k1 = 0;
    int k2 = 0;
    int csys = 0;
    bool sel = true;
    int ndiv = 0;
    double size = 0.0;
    OptionalAttr latt;
    int kb = 0;
    int ke = 0;
    std::vector<int> nodes;  // node chain k1 -> k2 once meshed (by LMESH or AMESH)
    std::vector<int> elems;  // line elements
};

struct AreaRec {
    std::vector<int> kps;
    std::vector<int> lines;
    bool sel = true;
    OptionalAttr aatt;
    bool meshed = false;
    std::vector<int> elems;
};

struct ElemRec {
    Attr attr;
    std::vector<int> nodes;
    bool sel = true;
    int line = 0;
    int area = 0;
    std::optional<Vec3> orientation;  // LATT KB direction used by LMESH
};

struct EtRec {
    QString name;
    std::array<int, 19> keyopt{};
};

struct SectionRec {
    QString type;
    QString subtype;
    QString name;
    std::vector<double> data;
    std::vector<double> layers;
    std::vector<double> control;
    QString offset;
};

struct InitialStateRec {
    bool stress = true;  // STRE, else EPEL
    std::array<double, 6> c{};
};

struct Component {
    EntityKind kind = EntityKind::Node;
    std::vector<int> ids;
};

struct CoordSystem {
    int kind = 0;  // 0 Cartesian, 1 cylindrical, 2 spherical
    Vec3 origin = Vec3::Zero();
    Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
};

using DofValues = std::array<std::optional<double>, 6>;

struct LoadSnapshot {
    int step = 0;
    QString analysis;
    std::map<int, DofValues> nodal;
    std::map<int, DofValues> keypoint;
};

// Repeated issues (one statement inside a loop) are listed once with a count.
struct IssueLog {
    int count = 0;
    std::vector<std::pair<QString, int>> entries;
    QHash<QString, int> index;
    void add(const QString& text) {
        ++count;
        if (const auto it = index.constFind(text); it != index.constEnd()) {
            ++entries[static_cast<std::size_t>(it.value())].second;
            return;
        }
        if (entries.size() < static_cast<std::size_t>(kMaxListedIssues)) {
            index.insert(text, static_cast<int>(entries.size()));
            entries.emplace_back(text, 1);
        }
    }
    void appendTo(QStringList* lines) const {
        int listed = 0;
        for (const auto& [text, n] : entries) {
            lines->push_back(n > 1 ? QStringLiteral("  %1  ×%2").arg(text).arg(n) : QStringLiteral("  ") + text);
            listed += n;
        }
        if (count > listed) {
            lines->push_back(QStringLiteral("  ……另有 %1 条").arg(count - listed));
        }
    }
};

struct UnitScale {
    QString label = QStringLiteral("SI");
    double length = 1.0;
    double force = 1.0;
    double mass = 1.0;
    bool declared = false;
    double stress() const { return force / (length * length); }
    double density() const { return mass / (length * length * length); }
};

enum class ElemFamily { Unsupported, Link, Beam, Shell, Mass, Spring, Auxiliary };

QString elementNameForNumber(int number) {
    static const QHash<int, QString> names = {
        {1, QStringLiteral("LINK1")},       {3, QStringLiteral("BEAM3")},       {4, QStringLiteral("BEAM4")},
        {8, QStringLiteral("LINK8")},       {10, QStringLiteral("LINK10")},     {11, QStringLiteral("LINK11")},
        {14, QStringLiteral("COMBIN14")},   {16, QStringLiteral("PIPE16")},     {18, QStringLiteral("PIPE18")},
        {20, QStringLiteral("PIPE20")},     {21, QStringLiteral("MASS21")},     {39, QStringLiteral("COMBIN39")},
        {40, QStringLiteral("COMBIN40")},   {41, QStringLiteral("SHELL41")},    {43, QStringLiteral("SHELL43")},
        {44, QStringLiteral("BEAM44")},     {45, QStringLiteral("SOLID45")},    {63, QStringLiteral("SHELL63")},
        {92, QStringLiteral("SOLID92")},    {93, QStringLiteral("SHELL93")},    {95, QStringLiteral("SOLID95")},
        {154, QStringLiteral("SURF154")},   {170, QStringLiteral("TARGE170")},  {173, QStringLiteral("CONTA173")},
        {174, QStringLiteral("CONTA174")},  {175, QStringLiteral("CONTA175")},  {178, QStringLiteral("CONTA178")},
        {180, QStringLiteral("LINK180")},   {181, QStringLiteral("SHELL181")},  {184, QStringLiteral("MPC184")},
        {185, QStringLiteral("SOLID185")},  {186, QStringLiteral("SOLID186")},  {187, QStringLiteral("SOLID187")},
        {188, QStringLiteral("BEAM188")},   {189, QStringLiteral("BEAM189")},   {200, QStringLiteral("MESH200")},
        {281, QStringLiteral("SHELL281")},  {288, QStringLiteral("PIPE288")},   {289, QStringLiteral("PIPE289")},
        {290, QStringLiteral("ELBOW290")},
    };
    return names.value(number, QStringLiteral("ELEM%1").arg(number));
}

ElemFamily elementFamily(const QString& name) {
    static const QSet<QString> links = {QStringLiteral("LINK1"), QStringLiteral("LINK8"), QStringLiteral("LINK10"),
                                        QStringLiteral("LINK11"), QStringLiteral("LINK180")};
    static const QSet<QString> beams = {QStringLiteral("BEAM3"),   QStringLiteral("BEAM4"),   QStringLiteral("BEAM23"),
                                        QStringLiteral("BEAM24"),  QStringLiteral("BEAM44"),  QStringLiteral("BEAM54"),
                                        QStringLiteral("BEAM188"), QStringLiteral("BEAM189"), QStringLiteral("PIPE16"),
                                        QStringLiteral("PIPE17"),  QStringLiteral("PIPE18"),  QStringLiteral("PIPE20"),
                                        QStringLiteral("PIPE59"),  QStringLiteral("PIPE288"), QStringLiteral("PIPE289"),
                                        QStringLiteral("ELBOW290")};
    static const QSet<QString> shells = {QStringLiteral("SHELL41"),  QStringLiteral("SHELL43"),  QStringLiteral("SHELL63"),
                                         QStringLiteral("SHELL93"),  QStringLiteral("SHELL143"), QStringLiteral("SHELL181"),
                                         QStringLiteral("SHELL281")};
    if (links.contains(name)) return ElemFamily::Link;
    if (beams.contains(name)) return ElemFamily::Beam;
    if (shells.contains(name)) return ElemFamily::Shell;
    if (name == QStringLiteral("MASS21")) return ElemFamily::Mass;
    if (name.startsWith(QStringLiteral("COMBIN")) || name == QStringLiteral("COMBI214")) return ElemFamily::Spring;
    if (name == QStringLiteral("MESH200")) return ElemFamily::Auxiliary;
    return ElemFamily::Unsupported;
}

bool isQuadraticLineElement(const QString& name) {
    return name == QStringLiteral("BEAM189") || name == QStringLiteral("PIPE289") || name == QStringLiteral("ELBOW290");
}

int beamOrientationNodeIndex(const QString& name) {
    return isQuadraticLineElement(name) ? 3 : 2;
}

QString analysisLabel(const QString& antype) {
    const QString a = antype.trimmed().toUpper();
    if (a.isEmpty() || a == QStringLiteral("0") || a.startsWith(QStringLiteral("STAT"))) return QStringLiteral("静力");
    if (a == QStringLiteral("1") || a.startsWith(QStringLiteral("BUCK"))) return QStringLiteral("屈曲");
    if (a == QStringLiteral("2") || a.startsWith(QStringLiteral("MODA"))) return QStringLiteral("模态");
    if (a == QStringLiteral("3") || a.startsWith(QStringLiteral("HARM"))) return QStringLiteral("谐响应");
    if (a == QStringLiteral("4") || a.startsWith(QStringLiteral("TRAN"))) return QStringLiteral("瞬态");
    if (a == QStringLiteral("7") || a.startsWith(QStringLiteral("SUBS"))) return QStringLiteral("子结构");
    if (a == QStringLiteral("8") || a.startsWith(QStringLiteral("SPEC"))) return QStringLiteral("谱分析");
    return a;
}

// Section plates for open/closed thin-walled shapes (section y = width, z = height).
struct Plate {
    double cy = 0.0;
    double cz = 0.0;
    double w = 0.0;
    double h = 0.0;
};

struct SectionProps {
    bool ok = false;
    double area = 0.0;
    double iy = 0.0;
    double iz = 0.0;
    double j = 0.0;
    QString kind;
    QJsonObject parameters;
};

SectionProps propsFromPlates(const std::vector<Plate>& plates, double torsion) {
    SectionProps props;
    double area = 0.0;
    double sy = 0.0;
    double sz = 0.0;
    for (const Plate& p : plates) {
        const double a = p.w * p.h;
        area += a;
        sy += a * p.cy;
        sz += a * p.cz;
    }
    if (!(area > 0.0)) {
        return props;
    }
    const double yc = sy / area;
    const double zc = sz / area;
    double iy = 0.0;
    double iz = 0.0;
    double openTorsion = 0.0;
    for (const Plate& p : plates) {
        const double a = p.w * p.h;
        iy += p.w * p.h * p.h * p.h / 12.0 + a * (p.cz - zc) * (p.cz - zc);
        iz += p.h * p.w * p.w * p.w / 12.0 + a * (p.cy - yc) * (p.cy - yc);
        const double longSide = std::max(p.w, p.h);
        const double shortSide = std::min(p.w, p.h);
        openTorsion += longSide * shortSide * shortSide * shortSide / 3.0;
    }
    props.ok = true;
    props.area = area;
    props.iy = iy;
    props.iz = iz;
    props.j = torsion > 0.0 ? torsion : openTorsion;
    return props;
}

SectionProps circularProps(double outerDiameter, double innerDiameter) {
    SectionProps props;
    if (!(outerDiameter > 0.0) || innerDiameter < 0.0 || innerDiameter >= outerDiameter) {
        return props;
    }
    const double d4 = std::pow(outerDiameter, 4.0) - std::pow(innerDiameter, 4.0);
    props.ok = true;
    props.area = kPi / 4.0 * (outerDiameter * outerDiameter - innerDiameter * innerDiameter);
    props.iy = kPi / 64.0 * d4;
    props.iz = props.iy;
    props.j = 2.0 * props.iy;
    props.kind = QStringLiteral("circular");
    props.parameters = QJsonObject{{QStringLiteral("shape"), QStringLiteral("circular")},
                                   {QStringLiteral("outerDiameter"), outerDiameter},
                                   {QStringLiteral("innerDiameter"), innerDiameter}};
    return props;
}

// ANSYS SECTYPE,BEAM subtypes and SECTYPE,PIPE, in model length units.
SectionProps beamSectionProps(const SectionRec& section) {
    const std::vector<double>& d = section.data;
    auto v = [&d](std::size_t i) { return i < d.size() ? d[i] : 0.0; };
    const QString type = section.type.toUpper();
    const QString sub = section.subtype.toUpper();
    if (type == QStringLiteral("PIPE")) {
        return circularProps(v(0), std::max(0.0, v(0) - 2.0 * v(1)));
    }
    if (type != QStringLiteral("BEAM")) {
        return {};
    }
    if (sub == QStringLiteral("RECT")) {
        const double b = v(0);
        const double h = v(1);
        SectionProps props = propsFromPlates({{0.0, 0.0, b, h}}, gt::model::solidRectangleTorsion(b, h));
        props.kind = QStringLiteral("rectangular");
        props.parameters = QJsonObject{{QStringLiteral("shape"), QStringLiteral("rectangular")},
                                       {QStringLiteral("width"), b},
                                       {QStringLiteral("height"), h}};
        return props;
    }
    if (sub == QStringLiteral("CSOLID")) {
        return circularProps(2.0 * v(0), 0.0);
    }
    if (sub == QStringLiteral("CTUBE")) {
        return circularProps(2.0 * v(1), 2.0 * v(0));
    }
    if (sub == QStringLiteral("I")) {
        // W1 bottom flange width, W2 top flange width, W3 depth, t1 bottom, t2 top, t3 web.
        const double w1 = v(0), w2 = v(1), depth = v(2), t1 = v(3), t2 = v(4), t3 = v(5);
        const double web = depth - t1 - t2;
        if (!(web > 0.0)) return {};
        SectionProps props = propsFromPlates({{0.0, t1 / 2.0, w1, t1},
                                              {0.0, depth - t2 / 2.0, w2, t2},
                                              {0.0, t1 + web / 2.0, t3, web}},
                                             0.0);
        if (std::abs(w1 - w2) <= 1.0e-12 * std::max(1.0, w1) && std::abs(t1 - t2) <= 1.0e-12 * std::max(1.0, t1)) {
            props.kind = QStringLiteral("h");
            props.parameters = QJsonObject{{QStringLiteral("shape"), QStringLiteral("h")},
                                           {QStringLiteral("height"), depth},
                                           {QStringLiteral("flangeWidth"), w1},
                                           {QStringLiteral("webThickness"), t3},
                                           {QStringLiteral("flangeThickness"), t1}};
        } else {
            props.kind = QStringLiteral("mono_i");
            props.parameters = QJsonObject{{QStringLiteral("shape"), QStringLiteral("mono_i")},
                                           {QStringLiteral("height"), depth},
                                           {QStringLiteral("topFlangeWidth"), w2},
                                           {QStringLiteral("topFlangeThickness"), t2},
                                           {QStringLiteral("bottomFlangeWidth"), w1},
                                           {QStringLiteral("bottomFlangeThickness"), t1},
                                           {QStringLiteral("webThickness"), t3}};
        }
        return props;
    }
    if (sub == QStringLiteral("CHAN")) {
        // W1 top flange width, W2 bottom flange width, W3 depth, t1 top, t2 bottom, t3 web.
        const double w1 = v(0), w2 = v(1), depth = v(2), t1 = v(3), t2 = v(4), t3 = v(5);
        const double web = depth - t1 - t2;
        if (!(web > 0.0)) return {};
        return propsFromPlates({{w1 / 2.0, depth - t1 / 2.0, w1, t1},
                                {w2 / 2.0, t2 / 2.0, w2, t2},
                                {t3 / 2.0, t2 + web / 2.0, t3, web}},
                               0.0);
    }
    if (sub == QStringLiteral("Z")) {
        const double w1 = v(0), w2 = v(1), depth = v(2), t1 = v(3), t2 = v(4), t3 = v(5);
        const double web = depth - t1 - t2;
        if (!(web > 0.0)) return {};
        return propsFromPlates({{w1 / 2.0, depth - t1 / 2.0, w1, t1},
                                {-w2 / 2.0, t2 / 2.0, w2, t2},
                                {0.0, t2 + web / 2.0, t3, web}},
                               0.0);
    }
    if (sub == QStringLiteral("L")) {
        // W1 leg along y, W2 leg along z, t1 thickness of the y leg, t2 thickness of the z leg.
        const double w1 = v(0), w2 = v(1), t1 = v(2), t2 = v(3);
        if (!(w2 - t1 > 0.0)) return {};
        return propsFromPlates({{w1 / 2.0, t1 / 2.0, w1, t1}, {t2 / 2.0, t1 + (w2 - t1) / 2.0, t2, w2 - t1}}, 0.0);
    }
    if (sub == QStringLiteral("T")) {
        // W1 flange width, W2 overall depth, t1 flange thickness, t2 stem thickness.
        const double w1 = v(0), depth = v(1), t1 = v(2), t2 = v(3);
        const double stem = depth - t1;
        if (!(stem > 0.0)) return {};
        return propsFromPlates({{0.0, depth - t1 / 2.0, w1, t1}, {0.0, stem / 2.0, t2, stem}}, 0.0);
    }
    if (sub == QStringLiteral("HREC")) {
        // W1 outer width (y), W2 outer height (z), t1/t2 left/right walls, t3/t4 bottom/top.
        const double w = v(0), h = v(1), t1 = v(2), t2 = v(3), t3 = v(4), t4 = v(5);
        const double inner = h - t3 - t4;
        if (!(inner > 0.0) || !(w - t1 - t2 > 0.0)) return {};
        const double bm = w - (t1 + t2) / 2.0;
        const double hm = h - (t3 + t4) / 2.0;
        const double perimeterOverT = bm / t3 + bm / t4 + hm / t1 + hm / t2;
        const double torsion = perimeterOverT > 0.0 ? 4.0 * bm * bm * hm * hm / perimeterOverT : 0.0;
        SectionProps props = propsFromPlates({{0.0, t3 / 2.0, w, t3},
                                              {0.0, h - t4 / 2.0, w, t4},
                                              {-w / 2.0 + t1 / 2.0, t3 + inner / 2.0, t1, inner},
                                              {w / 2.0 - t2 / 2.0, t3 + inner / 2.0, t2, inner}},
                                             torsion);
        if (std::abs(t1 - t2) <= 1.0e-12 * std::max(1.0, t1) && std::abs(t3 - t4) <= 1.0e-12 * std::max(1.0, t3)) {
            props.kind = QStringLiteral("box");
            props.parameters = QJsonObject{{QStringLiteral("shape"), QStringLiteral("box")},
                                           {QStringLiteral("outerWidth"), w},
                                           {QStringLiteral("outerHeight"), h},
                                           {QStringLiteral("webThickness"), t1},
                                           {QStringLiteral("flangeThickness"), t3}};
        }
        return props;
    }
    if (sub == QStringLiteral("ASEC")) {
        SectionProps props;
        props.ok = v(0) > 0.0;
        props.area = v(0);
        props.iy = v(1);
        props.iz = v(3);
        props.j = v(5) > 0.0 ? v(5) : v(1) + v(3);
        if (v(12) > 0.0) props.parameters.insert(QStringLiteral("shearFactorZ"), v(12));
        if (v(13) > 0.0) props.parameters.insert(QStringLiteral("shearFactorY"), v(13));
        return props;
    }
    return {};
}

double distanceChebyshev(const Vec3& a, const Vec3& b) {
    return (a - b).cwiseAbs().maxCoeff();
}

std::array<double, 3> metricOf(const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 d1 = b - a;
    const Vec3 d2 = c - a;
    return {d1.dot(d1), d1.dot(d2), d2.dot(d2)};
}

bool validMetric(const std::array<double, 3>& m) {
    return m[0] > 1.0e-18 && m[2] > 1.0e-18 && m[0] * m[2] - m[1] * m[1] > 1.0e-24;
}

// ---------------------------------------------------------------------------------------------
// The interpreter

class ApdlInterpreter final : public ExpressionHost {
public:
    explicit ApdlInterpreter(const QString& mainFile, gt::io::LoadProgressCallback progress = {})
        : progress_(std::move(progress)) {
        mainFile_ = QFileInfo(mainFile).absoluteFilePath();
        baseDir_ = QFileInfo(mainFile_).absolutePath();
        resetDatabase();
    }

    void runMainFile() { runFile(mainFile_, false); }

    bool buildModel(gt::model::GuiModel& guiModel, QString* log);

    // ExpressionHost
    EvalValue variable(const QString& name) override {
        const auto it = params_.constFind(name);
        if (it == params_.constEnd()) {
            if (name == QStringLiteral("_RETURN") || name == QStringLiteral("_STATUS")) {
                return numberValue(0.0);
            }
            throw ApdlError(QStringLiteral("参数 %1 未定义").arg(name));
        }
        const Param& p = it.value();
        switch (p.kind) {
        case Param::Kind::Number:
            return numberValue(p.number);
        case Param::Kind::Text:
            return textValue(p.text);
        default:
            break;
        }
        throw ApdlError(QStringLiteral("数组 %1 缺少下标").arg(name));
    }

    EvalValue call(const QString& name, const std::vector<EvalValue>& args) override;

private:
    // -------- program loading / control flow
    std::vector<Statement> loadStatements(const QString& path, int* fileIndex);
    std::shared_ptr<Program> buildProgram(std::vector<Statement> statements, const QString& name);
    Flow runFile(const QString& path, bool nested);
    Flow run(Program& program, int begin, int end);
    Flow execute(Program& program, int index, int* next);
    Flow dispatch(Program& program, int index, int* next, const QStringList& fields);
    Flow doLoop(Program& program, int index, const QStringList& fields);
    Flow doWhile(Program& program, int index, const QStringList& fields);
    Flow ifBlock(Program& program, int index);
    bool evaluateCondition(const QStringList& fields);
    bool compare(const QString& left, const QString& op, const QString& right);
    Flow singleLineIf(const QStringList& fields);
    Flow callMacro(const QString& name, const QStringList& argFields, int firstArg);
    std::shared_ptr<Program> findMacro(const QString& name);
    QString resolveFile(const QString& name, const QString& ext, const QString& dir = QString()) const;
    QString location(const Statement& st) const {
        return QStringLiteral("%1:%2").arg(QFileInfo(files_.value(st.file)).fileName()).arg(st.line);
    }
    QString here() const { return current_ != nullptr ? location(*current_) : QString(); }

    // -------- evaluation helpers
    EvalValue evaluate(const QString& expression) {
        ExpressionParser parser(*this, expression);
        return parser.parse();
    }
    double evalNumber(const QString& expression) {
        const EvalValue value = evaluate(expression);
        if (value.isText) {
            throw ApdlError(QStringLiteral("此处需要数值，但“%1”是字符串").arg(expression.trimmed()));
        }
        if (std::isnan(value.number)) {
            throw ResultsDependentError(QStringLiteral("“%1”的值依赖求解结果").arg(expression.trimmed()));
        }
        return value.number;
    }
    static QString field(const QStringList& f, int i) { return f.value(i).trimmed(); }
    static bool blank(const QStringList& f, int i) { return field(f, i).isEmpty(); }
    std::optional<double> optNumber(const QStringList& f, int i) {
        const QString text = field(f, i);
        if (text.isEmpty()) return std::nullopt;
        return evalNumber(text);
    }
    double number(const QStringList& f, int i, double fallback = 0.0) {
        const std::optional<double> v = optNumber(f, i);
        return v ? *v : fallback;
    }
    int integer(const QStringList& f, int i, int fallback = 0) {
        const std::optional<double> v = optNumber(f, i);
        return v ? nearestInt(*v) : fallback;
    }
    std::optional<int> optInteger(const QStringList& f, int i) {
        const std::optional<double> v = optNumber(f, i);
        if (!v) return std::nullopt;
        return nearestInt(*v);
    }
    QString label(const QStringList& f, int i) {
        QString text = unquote(field(f, i));
        const QString upper = text.toUpper();
        const auto it = params_.constFind(upper);
        if (it != params_.constEnd() && it->kind == Param::Kind::Text) {
            return it->text.trimmed().toUpper();
        }
        return upper;
    }
    QString substitutePercent(const QString& text);
    bool tryAssignment(const QString& text);
    void assignValues(const QString& name, const QString& subscript, const QStringList& values);
    void setScalar(const QString& name, double value) {
        Param p;
        p.number = value;
        params_.insert(name.toUpper(), p);
    }
    std::array<int, 3> subscriptIndices(const QString& subscript);
    Param& arrayParam(const QString& name);

    // -------- *GET / *VGET / *VREAD
    void cmdGet(const QStringList& f);
    double getValue(const QString& entity, const QStringList& f);
    void cmdVget(const QStringList& f);
    void cmdVfill(const QStringList& f);
    void cmdVread(Program& program, int index, const QStringList& f);
    void cmdDim(const QStringList& f);
    void storeArrayRun(const QString& target, const std::vector<double>& values);

    // -------- coordinate systems
    Vec3 toGlobal(const Vec3& local, int csysId) const;
    Vec3 toLocal(const Vec3& global, int csysId) const;
    const CoordSystem& coordSystem(int id) const {
        const auto it = csys_.find(id);
        if (it == csys_.end()) {
            throw ApdlError(QStringLiteral("坐标系 %1 未定义").arg(id));
        }
        return it->second;
    }
    void cmdLocal(const QStringList& f);
    void cmdCsFromPoints(const QStringList& f, bool keypoints);

    // -------- database helpers
    void resetDatabase();
    int nextNodeId() const {
        const int maxId = nodes_.empty() ? 0 : nodes_.rbegin()->first;
        return std::max(maxId + 1, numstrNode_);
    }
    int nextElemId() const {
        const int maxId = elems_.empty() ? 0 : elems_.rbegin()->first;
        return std::max(maxId + 1, numstrElem_);
    }
    template <typename T>
    static int lowestFree(const std::map<int, T>& map, int start) {
        int candidate = std::max(1, start);
        for (auto it = map.lower_bound(candidate); it != map.end() && it->first == candidate; ++it) {
            ++candidate;
        }
        return candidate;
    }
    std::vector<int> selectedIds(EntityKind kind) const;
    bool entityExists(EntityKind kind, int id) const;
    std::vector<int> entityList(EntityKind kind, const QStringList& f, int first, int second = -1, int third = -1,
                                bool blankMeansAll = true);
    int ensureKpNode(int kp);
    Vec3 interpolateOnLine(const LineRec& line, double t) const;
    double lineLength(const LineRec& line) const;
    int defaultDivisions(const LineRec& line, bool quadratic, std::optional<double> preferredSize);
    void ensureLineChain(int lineId, int divisions, bool quadratic);
    int addElement(int id, const std::vector<int>& nodes);
    int findLine(int k1, int k2) const;
    int createLine(int k1, int k2, int csys);
    void meshLines(const std::vector<int>& lineIds);
    void meshArea(int areaId);
    void remapNodes(const std::unordered_map<int, int>& mapping, bool merge);
    void remapElements(const std::unordered_map<int, int>& mapping, bool merge);
    void remapKeypoints(const std::unordered_map<int, int>& mapping, bool merge);
    void remapLines(const std::unordered_map<int, int>& mapping);
    void remapAreas(const std::unordered_map<int, int>& mapping);
    void mergeNodes(double tolerance);
    void mergeKeypoints(double tolerance);
    void mergeElements();
    void compressNumbers(EntityKind kind);
    void offsetNumbers(EntityKind kind, int offset);
    Vec3 nodeCoordinate(int id) const {
        const auto it = nodes_.find(id);
        if (it == nodes_.end()) {
            throw ApdlError(QStringLiteral("节点 %1 不存在").arg(id));
        }
        return it->second.x;
    }
    Vec3 kpCoordinate(int id) const {
        const auto it = kps_.find(id);
        if (it == kps_.end()) {
            throw ApdlError(QStringLiteral("关键点 %1 不存在").arg(id));
        }
        return it->second.x;
    }

    // -------- selection
    template <typename Map, typename Pred>
    void applySelection(Map& map, const QString& type, Pred pred);
    void cmdSelect(EntityKind kind, const QStringList& f);
    void cmdLinkedSelect(const QString& name, const QStringList& f);
    double selectTolerance(double vmin, double vmax) const {
        if (seltol_ > 0.0) return seltol_;
        if (vmin == vmax) return vmin == 0.0 ? 1.0e-6 : 0.005 * std::abs(vmin);
        return 1.0e-8 * std::abs(vmax - vmin);
    }

    // -------- command handlers
    void cmdNode(const QStringList& f);
    void cmdNgen(const QStringList& f);
    void cmdFill(const QStringList& f);
    void cmdElement(const QStringList& f, bool explicitId);
    void cmdEgen(const QStringList& f);
    void cmdEmodif(const QStringList& f);
    void cmdKeypoint(const QStringList& f);
    void cmdKgen(const QStringList& f);
    void cmdKfill(const QStringList& f);
    void cmdLine(const QStringList& f, bool straight);
    void cmdLdiv(const QStringList& f);
    void cmdArea(const QStringList& f);
    void cmdAreaFromLines(const QStringList& f);
    void cmdLesize(const QStringList& f);
    void cmdLatt(const QStringList& f);
    void cmdAatt(const QStringList& f);
    void cmdKatt(const QStringList& f);
    void cmdKmesh(const QStringList& f);
    void cmdEt(const QStringList& f);
    void cmdMp(const QStringList& f);
    void cmdMpdata(const QStringList& f);
    void cmdReal(const QStringList& f);
    void cmdSectype(const QStringList& f);
    void cmdSecdata(const QStringList& f);
    void cmdDof(const QStringList& f, bool keypoint);
    void cmdDofDelete(const QStringList& f, bool keypoint);
    void cmdDl(const QStringList& f);
    void cmdForce(const QStringList& f, bool keypoint);
    void cmdForceDelete(const QStringList& f, bool keypoint);
    void cmdInistate(const QStringList& f);
    void cmdComponent(const QStringList& f);
    void cmdCmsel(const QStringList& f);
    void cmdNummrg(const QStringList& f);
    void cmdCouple(const QStringList& f);
    void cmdConstraintEquation(const QStringList& f);
    void mergeCoupledNodes();
    void cmdUnits(const QStringList& f);
    void cmdNblock(Program& program, int index, int* next, const QStringList& f);
    void cmdEblock(Program& program, int index, int* next, const QStringList& f);
    void cmdRlblock(Program& program, int index, int* next, const QStringList& f);
    void cmdCmblock(Program& program, int index, int* next, const QStringList& f);
    void cmdEtblock(Program& program, int index, int* next, const QStringList& f);
    void skipDataBlock(Program& program, int index, int* next);
    void snapshotLoads(const QString& reason);
    void unsupported(const QString& name, const QString& detail = QString());
    void note(const QString& key, const QString& text) {
        if (!noteKeys_.contains(key)) {
            noteKeys_.insert(key);
            notes_.push_back(text);
        }
    }
    static int dofIndex(const QString& label, bool force);
    QString canonicalCommand(const QString& name) const;

    // -------- state
    QString mainFile_;
    QString baseDir_;
    QStringList files_;
    QHash<QString, Param> params_;
    QHash<QString, std::shared_ptr<Program>> macros_;
    QSet<QString> missingMacros_;
    std::vector<std::shared_ptr<Program>> retainedPrograms_;
    int macroDepth_ = 0;
    QString pendingGoto_;
    long long executed_ = 0;
    const Statement* current_ = nullptr;
    gt::io::LoadProgressCallback progress_;
    // Progress is the position in the main file (its *DO loops and macros run in place).
    const Program* mainProgram_ = nullptr;
    int mainStatement_ = 0;
    bool degreesMode_ = false;
    enum class Processor { Begin, Prep7, Solution, Post, Aux } processor_ = Processor::Begin;

    std::map<int, NodeRec> nodes_;
    std::map<int, KpRec> kps_;
    std::map<int, LineRec> lines_;
    std::map<int, AreaRec> areas_;
    std::map<int, ElemRec> elems_;
    std::map<int, EtRec> ets_;
    std::map<int, QHash<QString, double>> mats_;
    std::map<int, std::vector<double>> reals_;
    std::map<int, SectionRec> sections_;
    std::map<int, InitialStateRec> inistate_;
    std::map<int, InitialStateRec> inistateDeleted_;
    std::set<int> inistateRedefineSkipped_;
    QHash<QString, Component> components_;
    std::map<int, CoordSystem> csys_;
    int activeCsys_ = 0;
    Attr attr_;
    int lastElement_ = 0;
    int lastRealSet_ = 0;
    int currentSection_ = 0;
    int numstrNode_ = 1;
    int numstrElem_ = 1;
    int numstrKp_ = 1;
    int numstrLine_ = 1;
    int numstrArea_ = 1;
    double esizeSize_ = 0.0;
    int esizeDiv_ = 0;
    int desizeMinL_ = 3;
    int desizeMinH_ = 2;
    int mshape_ = 0;
    double seltol_ = 0.0;
    QString forceCumulation_ = QStringLiteral("REPL");
    bool inistateStress_ = true;
    bool inistateTypeSupported_ = true;
    int inistateCsys_ = -2;
    QStringList lastRepeatFields_;

    std::map<int, DofValues> nodalD_;
    std::map<int, DofValues> kpD_;
    std::map<int, DofValues> lineD_;
    std::map<int, DofValues> nodalF_;
    // CP sets and two-term CE (u_a - u_b = const) per coupled node pair, by DOF (UX..ROTZ).
    std::map<std::pair<int, int>, std::array<bool, 6>> couplings_;
    int couplingOffsets_ = 0;
    std::map<int, DofValues> kpF_;
    std::vector<LoadSnapshot> snapshots_;
    QString antype_ = QStringLiteral("0");
    int solveCount_ = 0;
    std::optional<Vec3> acel_;
    std::optional<double> uniformTemperature_;
    double referenceTemperature_ = 0.0;
    UnitScale units_;

    // -------- diagnostics
    IssueLog errors_;
    IssueLog resultsDependent_;
    std::map<QString, std::pair<int, QString>> unsupported_;
    std::map<QString, int> ignoredByProcessor_;
    QStringList notes_;
    QSet<QString> noteKeys_;
    QStringList externalFiles_;
    int macroCalls_ = 0;
    int defaultSizedLines_ = 0;
    int areaFallbackMeshes_ = 0;
    int upcoordCount_ = 0;
    int mergedNodeCount_ = 0;
    int coupledNodeMerges_ = 0;
};

// ---------------------------------------------------------------------------------------------
// Program loading and control flow

std::vector<Statement> ApdlInterpreter::loadStatements(const QString& path, int* fileIndex) {
    QString error;
    const std::optional<QString> text = readTextFile(path, &error);
    if (!text) {
        throw FatalApdlError(error);
    }
    files_.push_back(QFileInfo(path).absoluteFilePath());
    const int index = static_cast<int>(files_.size()) - 1;
    if (fileIndex != nullptr) {
        *fileIndex = index;
    }
    std::vector<Statement> statements;
    const QStringList lines = physicalLines(*text);
    statements.reserve(static_cast<std::size_t>(lines.size()));
    for (int lineNo = 0; lineNo < lines.size(); ++lineNo) {
        const QString& raw = lines.at(lineNo);
        const QString stripped = stripApdlComment(raw);
        const QStringList parts = splitOutsideQuotes(stripped, QLatin1Char('$'));
        for (const QString& part : parts) {
            const QString trimmed = part.trimmed();
            if (trimmed.isEmpty()) {
                continue;
            }
            if (trimmed.startsWith(QStringLiteral("C***"), Qt::CaseInsensitive)) {
                continue;
            }
            Statement st;
            st.text = trimmed;
            st.raw = parts.size() == 1 ? raw : part;
            st.file = index;
            st.line = lineNo + 1;
            statements.push_back(std::move(st));
        }
    }
    return statements;
}

std::shared_ptr<Program> ApdlInterpreter::buildProgram(std::vector<Statement> statements, const QString& name) {
    auto program = std::make_shared<Program>();
    program->name = name;
    program->statements = std::move(statements);
    struct Open {
        int index = 0;
        bool isIf = false;
    };
    std::vector<Open> stack;
    const int count = static_cast<int>(program->statements.size());
    auto fail = [&](int i, const QString& message) {
        throw FatalApdlError(QStringLiteral("%1：%2").arg(location(program->statements[static_cast<std::size_t>(i)]), message));
    };
    for (int i = 0; i < count; ++i) {
        const Statement& st = program->statements[static_cast<std::size_t>(i)];
        const QString cmd = leadingCommand(st.text);
        if (cmd.startsWith(QLatin1Char(':'))) {
            program->labels.insert(cmd.mid(1), i);
            continue;
        }
        if (cmd == QStringLiteral("*CREATE")) {
            int j = i + 1;
            while (j < count && leadingCommand(program->statements[static_cast<std::size_t>(j)].text) != QStringLiteral("*END")) {
                ++j;
            }
            if (j >= count) {
                fail(i, QStringLiteral("*CREATE 缺少对应的 *END"));
            }
            program->blockEnd[i] = j;
            i = j;
            continue;
        }
        if (cmd == QStringLiteral("*DO") || cmd == QStringLiteral("*DOWHILE")) {
            stack.push_back({i, false});
        } else if (cmd == QStringLiteral("*ENDDO")) {
            if (stack.empty() || stack.back().isIf) {
                fail(i, QStringLiteral("*ENDDO 没有对应的 *DO"));
            }
            program->blockEnd[stack.back().index] = i;
            stack.pop_back();
        } else if (cmd == QStringLiteral("*IF") && isBlockIf(st.text)) {
            stack.push_back({i, true});
            program->ifBranches[i] = {};
        } else if (cmd == QStringLiteral("*ELSEIF") || cmd == QStringLiteral("*ELSE")) {
            if (stack.empty() || !stack.back().isIf) {
                fail(i, QStringLiteral("%1 没有对应的 *IF").arg(cmd));
            }
            program->ifBranches[stack.back().index].push_back(i);
        } else if (cmd == QStringLiteral("*ENDIF")) {
            if (stack.empty() || !stack.back().isIf) {
                fail(i, QStringLiteral("*ENDIF 没有对应的 *IF"));
            }
            program->ifBranches[stack.back().index].push_back(i);
            stack.pop_back();
        }
    }
    if (!stack.empty()) {
        fail(stack.back().index, stack.back().isIf ? QStringLiteral("*IF 缺少 *ENDIF") : QStringLiteral("*DO 缺少 *ENDDO"));
    }
    return program;
}

Flow ApdlInterpreter::runFile(const QString& path, bool nested) {
    int fileIndex = 0;
    std::vector<Statement> statements = loadStatements(path, &fileIndex);
    if (nested) {
        externalFiles_.push_back(QFileInfo(path).fileName());
    }
    std::shared_ptr<Program> program = buildProgram(std::move(statements), QFileInfo(path).fileName());
    retainedPrograms_.push_back(program);
    if (!nested && mainProgram_ == nullptr) {
        mainProgram_ = program.get();
    }
    const Flow flow = run(*program, 0, static_cast<int>(program->statements.size()));
    if (flow == Flow::Goto) {
        throw FatalApdlError(QStringLiteral("找不到 *GO 跳转标签 :%1").arg(pendingGoto_));
    }
    return flow == Flow::Stop ? Flow::Stop : Flow::Normal;
}

Flow ApdlInterpreter::run(Program& program, int begin, int end) {
    int i = begin;
    while (i < end) {
        if (++executed_ > kMaxExecutedStatements) {
            throw FatalApdlError(QStringLiteral("执行语句数超过 %1，疑似死循环（%2）").arg(kMaxExecutedStatements).arg(here()));
        }
        if (&program == mainProgram_) {
            mainStatement_ = i;
        }
        if (progress_ && executed_ % 4096 == 0 && mainProgram_ != nullptr) {
            // Outside the statement's try block: a cancelling callback ends the whole run.
            progress_(static_cast<int>(90LL * mainStatement_ / std::max<std::size_t>(1, mainProgram_->statements.size())),
                      100,
                      QStringLiteral("Interpreting APDL commands..."));
        }
        const Statement& st = program.statements[static_cast<std::size_t>(i)];
        current_ = &st;
        int next = i + 1;
        Flow flow = Flow::Normal;
        try {
            flow = execute(program, i, &next);
        } catch (const FatalApdlError&) {
            throw;
        } catch (const ResultsDependentError& error) {
            resultsDependent_.add(QStringLiteral("%1  %2  （%3）").arg(location(st), st.text.left(80), error.message()));
        } catch (const ApdlError& error) {
            errors_.add(QStringLiteral("%1  %2  （%3）").arg(location(st), st.text.left(80), error.message()));
        } catch (const std::exception& error) {
            errors_.add(QStringLiteral("%1  %2  （%3）").arg(location(st), st.text.left(80), QString::fromLocal8Bit(error.what())));
        }
        if (flow == Flow::Goto) {
            const int target = program.labels.value(pendingGoto_, -1);
            if (target >= begin && target < end) {
                i = target + 1;
                continue;
            }
            return Flow::Goto;
        }
        if (flow != Flow::Normal) {
            return flow;
        }
        i = next;
    }
    return Flow::Normal;
}

Flow ApdlInterpreter::doLoop(Program& program, int index, const QStringList& f) {
    const int end = program.blockEnd.at(index);
    const QString var = field(f, 1).toUpper();
    if (!isIdentifier(var)) {
        throw ApdlError(QStringLiteral("*DO 循环变量无效"));
    }
    const double start = evalNumber(field(f, 2));
    const double stop = evalNumber(field(f, 3));
    const double inc = blank(f, 4) ? 1.0 : evalNumber(field(f, 4));
    if (inc == 0.0) {
        throw ApdlError(QStringLiteral("*DO 步长为 0"));
    }
    const double span = (stop - start) / inc;
    if (span < -1.0e-9) {
        return Flow::Normal;
    }
    const long long count = static_cast<long long>(std::floor(span + 1.0e-9)) + 1;
    for (long long k = 0; k < count; ++k) {
        setScalar(var, start + static_cast<double>(k) * inc);
        const Flow flow = run(program, index + 1, end);
        if (flow == Flow::Exit) {
            break;
        }
        if (flow == Flow::Normal || flow == Flow::Cycle) {
            continue;
        }
        return flow;
    }
    return Flow::Normal;
}

Flow ApdlInterpreter::doWhile(Program& program, int index, const QStringList& f) {
    const int end = program.blockEnd.at(index);
    while (evalNumber(field(f, 1)) > 0.0) {
        const Flow flow = run(program, index + 1, end);
        if (flow == Flow::Exit) {
            break;
        }
        if (flow == Flow::Normal || flow == Flow::Cycle) {
            continue;
        }
        return flow;
    }
    return Flow::Normal;
}

bool ApdlInterpreter::compare(const QString& left, const QString& opText, const QString& right) {
    const QString op = opText.trimmed().toUpper();
    const EvalValue a = left.trimmed().isEmpty() ? numberValue(0.0) : evaluate(left);
    const EvalValue b = right.trimmed().isEmpty() ? numberValue(0.0) : evaluate(right);
    if (a.isText || b.isText) {
        const QString sa = a.isText ? a.text.trimmed() : formatNumber(a.number);
        const QString sb = b.isText ? b.text.trimmed() : formatNumber(b.number);
        const bool equal = sa.compare(sb, Qt::CaseInsensitive) == 0;
        if (op == QStringLiteral("EQ")) return equal;
        if (op == QStringLiteral("NE")) return !equal;
        throw ApdlError(QStringLiteral("字符串只能用 EQ/NE 比较"));
    }
    if (std::isnan(a.number) || std::isnan(b.number)) {
        throw ResultsDependentError(QStringLiteral("*IF 条件依赖求解结果"));
    }
    const double x = a.number;
    const double y = b.number;
    const double tol = 1.0e-10 * std::max({1.0, std::abs(x), std::abs(y)});
    if (op == QStringLiteral("EQ")) return std::abs(x - y) <= tol;
    if (op == QStringLiteral("NE")) return std::abs(x - y) > tol;
    if (op == QStringLiteral("LT")) return x < y - tol;
    if (op == QStringLiteral("GT")) return x > y + tol;
    if (op == QStringLiteral("LE")) return x <= y + tol;
    if (op == QStringLiteral("GE")) return x >= y - tol;
    if (op == QStringLiteral("ABLT")) return std::abs(x) < std::abs(y) - tol;
    if (op == QStringLiteral("ABGT")) return std::abs(x) > std::abs(y) + tol;
    throw ApdlError(QStringLiteral("未知比较运算符 %1").arg(op));
}

bool ApdlInterpreter::evaluateCondition(const QStringList& f) {
    const bool first = compare(field(f, 1), field(f, 2), field(f, 3));
    const QString base1 = field(f, 4).toUpper();
    if (base1 == QStringLiteral("AND") || base1 == QStringLiteral("OR") || base1 == QStringLiteral("XOR")) {
        const bool second = compare(field(f, 5), field(f, 6), field(f, 7));
        if (base1 == QStringLiteral("AND")) return first && second;
        if (base1 == QStringLiteral("OR")) return first || second;
        return first != second;
    }
    return first;
}

Flow ApdlInterpreter::ifBlock(Program& program, int index) {
    const std::vector<int>& branches = program.ifBranches.at(index);
    std::vector<int> heads = {index};
    heads.insert(heads.end(), branches.begin(), branches.end() - 1);
    const int endif = branches.back();
    for (std::size_t k = 0; k < heads.size(); ++k) {
        const int head = heads[k];
        const int stop = k + 1 < heads.size() ? heads[k + 1] : endif;
        const Statement& st = program.statements[static_cast<std::size_t>(head)];
        const QString cmd = leadingCommand(st.text);
        bool take = cmd == QStringLiteral("*ELSE");
        if (!take) {
            QString text = st.text;
            if (text.contains(QLatin1Char('%'))) {
                text = substitutePercent(text);
            }
            take = evaluateCondition(splitTopLevel(text, QLatin1Char(',')));
        }
        if (take) {
            return run(program, head + 1, stop);
        }
    }
    return Flow::Normal;
}

Flow ApdlInterpreter::singleLineIf(const QStringList& f) {
    const QString base1 = field(f, 4).toUpper();
    const bool compound = base1 == QStringLiteral("AND") || base1 == QStringLiteral("OR") || base1 == QStringLiteral("XOR");
    const QString action = compound ? field(f, 8).toUpper() : base1;
    if (!evaluateCondition(f)) {
        return Flow::Normal;
    }
    if (action.startsWith(QLatin1Char(':'))) {
        pendingGoto_ = action.mid(1);
        return Flow::Goto;
    }
    if (action == QStringLiteral("STOP")) return Flow::Stop;
    if (action == QStringLiteral("EXIT")) return Flow::Exit;
    if (action == QStringLiteral("CYCLE")) return Flow::Cycle;
    throw ApdlError(QStringLiteral("*IF 动作 %1 无法识别").arg(action));
}

QString ApdlInterpreter::resolveFile(const QString& nameText, const QString& extText, const QString& dirText) const {
    const QString name = unquote(nameText).trimmed();
    const QString ext = unquote(extText).trimmed();
    if (name.isEmpty()) {
        return QString();
    }
    QStringList candidates;
    if (!ext.isEmpty()) {
        candidates.push_back(name + QLatin1Char('.') + ext);
    }
    candidates.push_back(name);
    QStringList dirs;
    if (!dirText.trimmed().isEmpty()) {
        dirs.push_back(unquote(dirText));
    }
    if (current_ != nullptr) {
        dirs.push_back(QFileInfo(files_.value(current_->file)).absolutePath());
    }
    dirs.push_back(baseDir_);
    for (const QString& candidate : candidates) {
        QString path = candidate;
        if (!dirText.trimmed().isEmpty()) {
            path = QDir(unquote(dirText)).filePath(candidate);
        }
        const QFileInfo direct(path);
        if (direct.isAbsolute() && direct.isFile()) {
            return direct.absoluteFilePath();
        }
        const QString baseName = candidate.section(QRegularExpression(QStringLiteral("[\\\\/]")), -1);
        for (const QString& dir : dirs) {
            const QDir directory(dir);
            if (directory.exists(baseName) && QFileInfo(directory.filePath(baseName)).isFile()) {
                return directory.absoluteFilePath(baseName);
            }
            const QStringList entries = directory.entryList(QDir::Files);
            for (const QString& entry : entries) {
                if (entry.compare(baseName, Qt::CaseInsensitive) == 0) {
                    return directory.absoluteFilePath(entry);
                }
            }
        }
    }
    return QString();
}

std::shared_ptr<Program> ApdlInterpreter::findMacro(const QString& name) {
    const QString key = name.toUpper();
    if (const auto it = macros_.constFind(key); it != macros_.constEnd()) {
        return it.value();
    }
    if (!isIdentifier(name) || missingMacros_.contains(key)) {
        return nullptr;
    }
    for (const QString& ext : {QStringLiteral("mac"), QStringLiteral("MAC"), QString()}) {
        const QString path = resolveFile(name.toLower(), ext);
        if (path.isEmpty() || QFileInfo(path).absoluteFilePath() == mainFile_) {
            continue;
        }
        int fileIndex = 0;
        std::shared_ptr<Program> program = buildProgram(loadStatements(path, &fileIndex), QFileInfo(path).fileName());
        externalFiles_.push_back(QFileInfo(path).fileName());
        macros_.insert(key, program);
        return program;
    }
    missingMacros_.insert(key);
    return nullptr;
}

Flow ApdlInterpreter::callMacro(const QString& name, const QStringList& f, int firstArg) {
    std::shared_ptr<Program> program = findMacro(name);
    if (!program) {
        throw ApdlError(QStringLiteral("找不到宏 %1").arg(name));
    }
    if (macroDepth_ >= kMaxMacroDepth) {
        throw FatalApdlError(QStringLiteral("宏嵌套层数超过 %1（%2）").arg(kMaxMacroDepth).arg(here()));
    }
    std::vector<std::pair<QString, std::optional<Param>>> saved;
    for (int a = 0; a < 19; ++a) {
        const QString argName = a < 9 ? QStringLiteral("ARG%1").arg(a + 1) : QStringLiteral("AR%1").arg(a + 1);
        const auto it = params_.constFind(argName);
        saved.emplace_back(argName, it == params_.constEnd() ? std::nullopt : std::optional<Param>(it.value()));
        const QString text = field(f, firstArg + a);
        Param p;
        if (!text.isEmpty()) {
            const EvalValue value = evaluate(text);
            if (value.isText) {
                p.kind = Param::Kind::Text;
                p.text = value.text;
            } else {
                p.number = value.number;
            }
        }
        params_.insert(argName, p);
    }
    ++macroDepth_;
    ++macroCalls_;
    Flow flow = Flow::Normal;
    try {
        flow = run(*program, 0, static_cast<int>(program->statements.size()));
    } catch (...) {
        --macroDepth_;
        throw;
    }
    --macroDepth_;
    for (const auto& [argName, value] : saved) {
        if (value) {
            params_.insert(argName, *value);
        } else {
            params_.remove(argName);
        }
    }
    if (flow == Flow::Goto) {
        throw ApdlError(QStringLiteral("宏 %1 中找不到跳转标签 :%2").arg(name, pendingGoto_));
    }
    return flow == Flow::Stop ? Flow::Stop : Flow::Normal;
}

// ---------------------------------------------------------------------------------------------
// Parameters

QString ApdlInterpreter::substitutePercent(const QString& text) {
    static const QRegularExpression re(QStringLiteral("%([A-Za-z_][A-Za-z0-9_]*(?:\\([^%]*\\))?)%"));
    QString result;
    qsizetype last = 0;
    QRegularExpressionMatchIterator it = re.globalMatch(text);
    while (it.hasNext()) {
        const QRegularExpressionMatch match = it.next();
        result += text.mid(last, match.capturedStart() - last);
        QString replacement = match.captured(0);
        try {
            const EvalValue value = evaluate(match.captured(1));
            replacement = value.isText ? value.text.trimmed() : formatNumber(value.number);
        } catch (const ApdlError&) {
        }
        result += replacement;
        last = match.capturedEnd();
    }
    result += text.mid(last);
    return result;
}

std::array<int, 3> ApdlInterpreter::subscriptIndices(const QString& subscript) {
    std::array<int, 3> index = {1, 1, 1};
    const QStringList parts = splitTopLevel(subscript, QLatin1Char(','));
    for (int d = 0; d < std::min<int>(3, static_cast<int>(parts.size())); ++d) {
        if (!parts.at(d).trimmed().isEmpty()) {
            index[static_cast<std::size_t>(d)] = nearestInt(evalNumber(parts.at(d)));
        }
    }
    return index;
}

Param& ApdlInterpreter::arrayParam(const QString& name) {
    const auto it = params_.find(name.toUpper());
    if (it == params_.end() || !it->isArray()) {
        throw ApdlError(QStringLiteral("数组 %1 未用 *DIM 定义").arg(name));
    }
    return it.value();
}

bool ApdlInterpreter::tryAssignment(const QString& text) {
    const qsizetype eq = indexOfTopLevel(text, QLatin1Char('='));
    if (eq <= 0) {
        return false;
    }
    const QString lhs = text.left(eq).trimmed();
    if (splitTopLevel(lhs, QLatin1Char(',')).size() > 1) {
        return false;
    }
    static const QRegularExpression re(QStringLiteral("^([A-Za-z_][A-Za-z0-9_]*)\\s*(?:\\((.*)\\))?$"));
    const QRegularExpressionMatch match = re.match(lhs);
    if (!match.hasMatch()) {
        return false;
    }
    assignValues(match.captured(1), match.captured(2), splitTopLevel(text.mid(eq + 1), QLatin1Char(',')));
    return true;
}

void ApdlInterpreter::assignValues(const QString& rawName, const QString& subscript, const QStringList& values) {
    const QString name = rawName.toUpper();
    if (name.size() > 32) {
        throw ApdlError(QStringLiteral("参数名 %1 超过 32 个字符").arg(name));
    }
    if (subscript.trimmed().isEmpty()) {
        const QString first = values.value(0).trimmed();
        if (values.size() <= 1 || (params_.contains(name) && !params_.value(name).isArray())) {
            if (first.isEmpty()) {
                params_.remove(name);
                return;
            }
            const EvalValue value = evaluate(first);
            Param p;
            if (value.isText) {
                p.kind = Param::Kind::Text;
                p.text = value.text;
            } else {
                p.number = value.number;
            }
            params_.insert(name, p);
            return;
        }
        if (!params_.contains(name)) {
            Param p;
            p.kind = Param::Kind::Array;
            p.dims = {static_cast<int>(values.size()), 1, 1};
            p.numbers.assign(static_cast<std::size_t>(values.size()), 0.0);
            params_.insert(name, p);
        }
    }
    Param& p = arrayParam(name);
    std::array<int, 3> index = subscript.trimmed().isEmpty() ? std::array<int, 3>{1, 1, 1} : subscriptIndices(subscript);
    for (const QString& valueText : values) {
        const QString trimmed = valueText.trimmed();
        if (!trimmed.isEmpty()) {
            const qsizetype off = p.offset(index);
            if (off < 0) {
                throw ApdlError(QStringLiteral("数组 %1 下标 (%2,%3,%4) 越界").arg(name).arg(index[0]).arg(index[1]).arg(index[2]));
            }
            const EvalValue value = evaluate(trimmed);
            if (p.kind == Param::Kind::TextArray) {
                p.texts[static_cast<std::size_t>(off)] = value.isText ? value.text : formatNumber(value.number);
            } else {
                if (value.isText) {
                    throw ApdlError(QStringLiteral("数值数组 %1 不能存入字符串").arg(name));
                }
                p.numbers[static_cast<std::size_t>(off)] = value.number;
            }
        }
        ++index[0];
    }
}

void ApdlInterpreter::cmdDim(const QStringList& f) {
    const QString name = field(f, 1).toUpper();
    if (!isIdentifier(name)) {
        throw ApdlError(QStringLiteral("*DIM 参数名无效"));
    }
    const QString type = label(f, 2).isEmpty() ? QStringLiteral("ARRAY") : label(f, 2);
    Param p;
    p.dims = {std::max(1, integer(f, 3, 1)), std::max(1, integer(f, 4, 1)), std::max(1, integer(f, 5, 1))};
    if (type == QStringLiteral("STRING")) {
        p.kind = Param::Kind::Text;
        params_.insert(name, p);
        return;
    }
    if (type == QStringLiteral("CHAR")) {
        p.kind = Param::Kind::TextArray;
    } else if (type == QStringLiteral("ARRAY") || type == QStringLiteral("TABLE")) {
        p.kind = Param::Kind::Array;
        p.table = type == QStringLiteral("TABLE");
    } else {
        throw ApdlError(QStringLiteral("不支持 *DIM 类型 %1").arg(type));
    }
    const qsizetype extra = p.table ? 1 : 0;
    const qsizetype size = (p.dims[0] + extra) * (p.dims[1] + extra) * (p.dims[2] + extra);
    if (size > 50000000) {
        throw ApdlError(QStringLiteral("*DIM 数组 %1 过大").arg(name));
    }
    if (p.kind == Param::Kind::TextArray) {
        p.texts.assign(static_cast<std::size_t>(size), QString());
    } else {
        p.numbers.assign(static_cast<std::size_t>(size), 0.0);
    }
    params_.insert(name, p);
}

void ApdlInterpreter::storeArrayRun(const QString& target, const std::vector<double>& values) {
    static const QRegularExpression re(QStringLiteral("^([A-Za-z_][A-Za-z0-9_]*)\\s*(?:\\((.*)\\))?$"));
    const QRegularExpressionMatch match = re.match(target.trimmed());
    if (!match.hasMatch()) {
        throw ApdlError(QStringLiteral("目标数组“%1”无效").arg(target));
    }
    Param& p = arrayParam(match.captured(1));
    std::array<int, 3> index = match.captured(2).trimmed().isEmpty() ? std::array<int, 3>{1, 1, 1}
                                                                      : subscriptIndices(match.captured(2));
    for (double value : values) {
        const qsizetype off = p.offset(index);
        if (off < 0) {
            break;
        }
        if (p.kind == Param::Kind::Array) {
            p.numbers[static_cast<std::size_t>(off)] = value;
        }
        ++index[0];
    }
}

EvalValue ApdlInterpreter::call(const QString& name, const std::vector<EvalValue>& args) {
    if (const auto it = params_.find(name); it != params_.end() && it->isArray()) {
        std::array<int, 3> index = {1, 1, 1};
        for (std::size_t d = 0; d < std::min<std::size_t>(3, args.size()); ++d) {
            if (args[d].isText || std::isnan(args[d].number)) {
                throw ResultsDependentError(QStringLiteral("数组 %1 的下标无效或依赖求解结果").arg(name));
            }
            index[d] = nearestInt(args[d].number);
        }
        const qsizetype off = it->offset(index);
        if (off < 0) {
            throw ApdlError(QStringLiteral("数组 %1 下标 (%2,%3,%4) 越界").arg(name).arg(index[0]).arg(index[1]).arg(index[2]));
        }
        if (it->kind == Param::Kind::TextArray) {
            return textValue(it->texts[static_cast<std::size_t>(off)]);
        }
        return numberValue(it->numbers[static_cast<std::size_t>(off)]);
    }
    auto arg = [&](std::size_t i) {
        if (i >= args.size()) {
            throw ApdlError(QStringLiteral("函数 %1 参数不足").arg(name));
        }
        if (args[i].isText) {
            throw ApdlError(QStringLiteral("函数 %1 需要数值参数").arg(name));
        }
        return args[i].number;
    };
    auto text = [&](std::size_t i) {
        if (i >= args.size()) {
            throw ApdlError(QStringLiteral("函数 %1 参数不足").arg(name));
        }
        return args[i].isText ? args[i].text : formatNumber(args[i].number);
    };
    const double angleIn = degreesMode_ ? kDegToRad : 1.0;
    const double angleOut = degreesMode_ ? 1.0 / kDegToRad : 1.0;
    if (name == QStringLiteral("ABS")) return numberValue(std::abs(arg(0)));
    if (name == QStringLiteral("SIGN")) return numberValue(std::abs(arg(0)) * (arg(1) < 0.0 ? -1.0 : 1.0));
    if (name == QStringLiteral("CXABS")) return numberValue(std::hypot(arg(0), arg(1)));
    if (name == QStringLiteral("EXP")) return numberValue(std::exp(arg(0)));
    if (name == QStringLiteral("LOG") || name == QStringLiteral("LOG10")) {
        const double x = arg(0);
        if (!(x > 0.0) && !std::isnan(x)) throw ApdlError(QStringLiteral("%1 的参数必须为正").arg(name));
        return numberValue(name == QStringLiteral("LOG") ? std::log(x) : std::log10(x));
    }
    if (name == QStringLiteral("SQRT")) {
        const double x = arg(0);
        if (x < 0.0) throw ApdlError(QStringLiteral("SQRT 的参数为负"));
        return numberValue(std::sqrt(x));
    }
    if (name == QStringLiteral("NINT")) return numberValue(std::round(arg(0)));
    if (name == QStringLiteral("INT")) return numberValue(std::trunc(arg(0)));
    if (name == QStringLiteral("MOD")) {
        const double b = arg(1);
        return numberValue(b == 0.0 ? 0.0 : std::fmod(arg(0), b));
    }
    if (name == QStringLiteral("MIN") || name == QStringLiteral("MAX")) {
        double value = arg(0);
        for (std::size_t i = 1; i < args.size(); ++i) {
            value = name == QStringLiteral("MIN") ? std::min(value, arg(i)) : std::max(value, arg(i));
        }
        return numberValue(value);
    }
    if (name == QStringLiteral("SIN")) return numberValue(std::sin(arg(0) * angleIn));
    if (name == QStringLiteral("COS")) return numberValue(std::cos(arg(0) * angleIn));
    if (name == QStringLiteral("TAN")) return numberValue(std::tan(arg(0) * angleIn));
    if (name == QStringLiteral("SINH")) return numberValue(std::sinh(arg(0)));
    if (name == QStringLiteral("COSH")) return numberValue(std::cosh(arg(0)));
    if (name == QStringLiteral("TANH")) return numberValue(std::tanh(arg(0)));
    if (name == QStringLiteral("ASIN") || name == QStringLiteral("ACOS")) {
        const double x = arg(0);
        if (std::abs(x) > 1.0 + 1.0e-12) throw ApdlError(QStringLiteral("%1 的参数超出 [-1,1]").arg(name));
        const double c = std::clamp(x, -1.0, 1.0);
        return numberValue((name == QStringLiteral("ASIN") ? std::asin(c) : std::acos(c)) * angleOut);
    }
    if (name == QStringLiteral("ATAN")) return numberValue(std::atan(arg(0)) * angleOut);
    if (name == QStringLiteral("ATAN2")) return numberValue(std::atan2(arg(0), arg(1)) * angleOut);
    if (name == QStringLiteral("RAND") || name == QStringLiteral("GDIS")) {
        throw ApdlError(QStringLiteral("%1 产生随机数，导入结果不可复现").arg(name));
    }
    if (name == QStringLiteral("STRCAT")) return textValue(text(0).trimmed() + text(1).trimmed());
    if (name == QStringLiteral("UPCASE")) return textValue(text(0).toUpper());
    if (name == QStringLiteral("LWCASE")) return textValue(text(0).toLower());
    if (name == QStringLiteral("STRLENG")) return numberValue(static_cast<double>(text(0).trimmed().size()));
    if (name == QStringLiteral("STRPOS")) return numberValue(static_cast<double>(text(0).indexOf(text(1)) + 1));
    if (name == QStringLiteral("STRSUB")) {
        const int start = nearestInt(arg(1));
        const int length = nearestInt(arg(2));
        return textValue(text(0).mid(std::max(0, start - 1), std::max(0, length)));
    }
    if (name == QStringLiteral("CHRVAL")) return textValue(formatNumber(arg(0)));
    if (name == QStringLiteral("VALCHR")) {
        bool ok = false;
        const double value = text(0).trimmed().toDouble(&ok);
        return numberValue(ok ? value : 0.0);
    }
    // Get functions on the current database.
    auto coordinateOf = [&](const Vec3& global, int component) {
        return numberValue(toLocal(global, activeCsys_)(component));
    };
    if (name == QStringLiteral("NX") || name == QStringLiteral("NY") || name == QStringLiteral("NZ")) {
        return coordinateOf(nodeCoordinate(nearestInt(arg(0))), name == QStringLiteral("NX") ? 0 : (name == QStringLiteral("NY") ? 1 : 2));
    }
    if (name == QStringLiteral("KX") || name == QStringLiteral("KY") || name == QStringLiteral("KZ")) {
        return coordinateOf(kpCoordinate(nearestInt(arg(0))), name == QStringLiteral("KX") ? 0 : (name == QStringLiteral("KY") ? 1 : 2));
    }
    if (name == QStringLiteral("NODE") || name == QStringLiteral("KP")) {
        const Vec3 point = toGlobal(Vec3(arg(0), arg(1), arg(2)), activeCsys_);
        int best = 0;
        double bestDistance = std::numeric_limits<double>::max();
        if (name == QStringLiteral("NODE")) {
            for (const auto& [id, node] : nodes_) {
                const double d = (node.x - point).squaredNorm();
                if (node.sel && d < bestDistance) { bestDistance = d; best = id; }
            }
        } else {
            for (const auto& [id, kp] : kps_) {
                const double d = (kp.x - point).squaredNorm();
                if (kp.sel && d < bestDistance) { bestDistance = d; best = id; }
            }
        }
        return numberValue(best);
    }
    if (name == QStringLiteral("DISTND")) return numberValue((nodeCoordinate(nearestInt(arg(0))) - nodeCoordinate(nearestInt(arg(1)))).norm());
    if (name == QStringLiteral("DISTKP")) return numberValue((kpCoordinate(nearestInt(arg(0))) - kpCoordinate(nearestInt(arg(1)))).norm());
    if (name == QStringLiteral("NELEM")) {
        const auto it = elems_.find(nearestInt(arg(0)));
        const int pos = nearestInt(arg(1));
        if (it == elems_.end() || pos < 1 || pos > static_cast<int>(it->second.nodes.size())) return numberValue(0.0);
        return numberValue(it->second.nodes[static_cast<std::size_t>(pos - 1)]);
    }
    if (name == QStringLiteral("CENTRX") || name == QStringLiteral("CENTRY") || name == QStringLiteral("CENTRZ")) {
        const auto it = elems_.find(nearestInt(arg(0)));
        if (it == elems_.end() || it->second.nodes.empty()) throw ApdlError(QStringLiteral("单元不存在"));
        Vec3 c = Vec3::Zero();
        for (int n : it->second.nodes) c += nodeCoordinate(n);
        c /= static_cast<double>(it->second.nodes.size());
        return coordinateOf(c, name == QStringLiteral("CENTRX") ? 0 : (name == QStringLiteral("CENTRY") ? 1 : 2));
    }
    auto selectStatus = [&](const auto& map) {
        const auto it = map.find(nearestInt(arg(0)));
        return numberValue(it == map.end() ? 0.0 : (it->second.sel ? 1.0 : -1.0));
    };
    if (name == QStringLiteral("NSEL")) return selectStatus(nodes_);
    if (name == QStringLiteral("ESEL")) return selectStatus(elems_);
    if (name == QStringLiteral("KSEL")) return selectStatus(kps_);
    if (name == QStringLiteral("LSEL")) return selectStatus(lines_);
    if (name == QStringLiteral("ASEL")) return selectStatus(areas_);
    auto nextSelected = [&](const auto& map) {
        for (auto it = map.upper_bound(nearestInt(arg(0))); it != map.end(); ++it) {
            if (it->second.sel) return numberValue(it->first);
        }
        return numberValue(0.0);
    };
    if (name == QStringLiteral("NDNEXT")) return nextSelected(nodes_);
    if (name == QStringLiteral("ELNEXT")) return nextSelected(elems_);
    if (name == QStringLiteral("KPNEXT")) return nextSelected(kps_);
    if (name == QStringLiteral("LSNEXT")) return nextSelected(lines_);
    if (name == QStringLiteral("ARNEXT")) return nextSelected(areas_);
    static const QSet<QString> resultFunctions = {
        QStringLiteral("UX"), QStringLiteral("UY"), QStringLiteral("UZ"), QStringLiteral("ROTX"), QStringLiteral("ROTY"),
        QStringLiteral("ROTZ"), QStringLiteral("TEMP"), QStringLiteral("PRES"), QStringLiteral("VX"), QStringLiteral("VY"),
        QStringLiteral("VZ"), QStringLiteral("VOLT"), QStringLiteral("MAG")};
    if (resultFunctions.contains(name)) {
        return numberValue(kUnknown);
    }
    throw ApdlError(QStringLiteral("不支持函数或未定义数组 %1").arg(name));
}

// ---------------------------------------------------------------------------------------------
// Coordinate systems

Vec3 ApdlInterpreter::toGlobal(const Vec3& local, int csysId) const {
    const CoordSystem& cs = coordSystem(csysId);
    Vec3 c = local;
    if (cs.kind == 1) {
        const double r = local(0);
        const double theta = local(1) * kDegToRad;
        c = Vec3(r * std::cos(theta), r * std::sin(theta), local(2));
    } else if (cs.kind == 2) {
        const double r = local(0);
        const double theta = local(1) * kDegToRad;
        const double phi = local(2) * kDegToRad;
        c = Vec3(r * std::cos(phi) * std::cos(theta), r * std::cos(phi) * std::sin(theta), r * std::sin(phi));
    }
    return cs.origin + Vec3(cs.axes * Eigen::Vector3d(c(0), c(1), c(2)));
}

Vec3 ApdlInterpreter::toLocal(const Vec3& global, int csysId) const {
    const CoordSystem& cs = coordSystem(csysId);
    const Eigen::Vector3d rel(global(0) - cs.origin(0), global(1) - cs.origin(1), global(2) - cs.origin(2));
    const Eigen::Vector3d c = cs.axes.transpose() * rel;
    if (cs.kind == 1) {
        return Vec3(std::hypot(c(0), c(1)), std::atan2(c(1), c(0)) / kDegToRad, c(2));
    }
    if (cs.kind == 2) {
        return Vec3(c.norm(), std::atan2(c(1), c(0)) / kDegToRad, std::atan2(c(2), std::hypot(c(0), c(1))) / kDegToRad);
    }
    return Vec3(c(0), c(1), c(2));
}

void ApdlInterpreter::cmdLocal(const QStringList& f) {
    const int id = integer(f, 1, 0);
    if (id <= 10) {
        throw ApdlError(QStringLiteral("局部坐标系编号必须大于 10"));
    }
    CoordSystem cs;
    cs.kind = integer(f, 2, 0);
    if (cs.kind < 0 || cs.kind > 2) {
        throw ApdlError(QStringLiteral("不支持坐标系类型 %1").arg(cs.kind));
    }
    cs.origin = Vec3(number(f, 3), number(f, 4), number(f, 5));
    const double thxy = number(f, 6) * kDegToRad;
    const double thyz = number(f, 7) * kDegToRad;
    const double thzx = number(f, 8) * kDegToRad;
    const Eigen::Matrix3d rz = Eigen::AngleAxisd(thxy, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d rx = Eigen::AngleAxisd(thyz, Eigen::Vector3d::UnitX()).toRotationMatrix();
    const Eigen::Matrix3d ry = Eigen::AngleAxisd(thzx, Eigen::Vector3d::UnitY()).toRotationMatrix();
    cs.axes = rz * rx * ry;
    csys_[id] = cs;
    activeCsys_ = id;
}

void ApdlInterpreter::cmdCsFromPoints(const QStringList& f, bool keypoints) {
    const int id = integer(f, 1, 0);
    if (id <= 10) {
        throw ApdlError(QStringLiteral("局部坐标系编号必须大于 10"));
    }
    CoordSystem cs;
    cs.kind = integer(f, 2, 0);
    if (cs.kind < 0 || cs.kind > 2) {
        throw ApdlError(QStringLiteral("不支持坐标系类型 %1").arg(cs.kind));
    }
    auto point = [&](int i) { return keypoints ? kpCoordinate(integer(f, i)) : nodeCoordinate(integer(f, i)); };
    const Vec3 origin = point(3);
    const Vec3 xPoint = point(4);
    const Vec3 planePoint = point(5);
    const Eigen::Vector3d ex = Eigen::Vector3d(xPoint(0) - origin(0), xPoint(1) - origin(1), xPoint(2) - origin(2)).normalized();
    Eigen::Vector3d inPlane(planePoint(0) - origin(0), planePoint(1) - origin(1), planePoint(2) - origin(2));
    Eigen::Vector3d ez = ex.cross(inPlane);
    if (ez.norm() < 1.0e-12 || !ex.allFinite()) {
        throw ApdlError(QStringLiteral("定义坐标系的三点共线"));
    }
    ez.normalize();
    const Eigen::Vector3d ey = ez.cross(ex);
    cs.origin = origin;
    cs.axes.col(0) = ex;
    cs.axes.col(1) = ey;
    cs.axes.col(2) = ez;
    csys_[id] = cs;
    activeCsys_ = id;
}

// ---------------------------------------------------------------------------------------------
// Database helpers

void ApdlInterpreter::resetDatabase() {
    nodes_.clear();
    kps_.clear();
    lines_.clear();
    areas_.clear();
    elems_.clear();
    ets_.clear();
    mats_.clear();
    reals_.clear();
    sections_.clear();
    inistate_.clear();
    inistateRedefineSkipped_.clear();
    components_.clear();
    csys_.clear();
    csys_[0] = CoordSystem{0, Vec3::Zero(), Eigen::Matrix3d::Identity()};
    csys_[1] = CoordSystem{1, Vec3::Zero(), Eigen::Matrix3d::Identity()};
    csys_[2] = CoordSystem{2, Vec3::Zero(), Eigen::Matrix3d::Identity()};
    csys_[4] = CoordSystem{0, Vec3::Zero(), Eigen::Matrix3d::Identity()};
    activeCsys_ = 0;
    attr_ = Attr{};
    lastElement_ = 0;
    lastRealSet_ = 0;
    currentSection_ = 0;
    numstrNode_ = numstrElem_ = numstrKp_ = numstrLine_ = numstrArea_ = 1;
    esizeSize_ = 0.0;
    esizeDiv_ = 0;
    desizeMinL_ = 3;
    desizeMinH_ = 2;
    mshape_ = 0;
    seltol_ = 0.0;
    forceCumulation_ = QStringLiteral("REPL");
    inistateStress_ = true;
    inistateCsys_ = -2;
    nodalD_.clear();
    kpD_.clear();
    lineD_.clear();
    nodalF_.clear();
    kpF_.clear();
    couplings_.clear();
    couplingOffsets_ = 0;
    snapshots_.clear();
    antype_ = QStringLiteral("0");
    acel_.reset();
    uniformTemperature_.reset();
    referenceTemperature_ = 0.0;
}

std::vector<int> ApdlInterpreter::selectedIds(EntityKind kind) const {
    std::vector<int> ids;
    auto collect = [&ids](const auto& map) {
        for (const auto& [id, entity] : map) {
            if (entity.sel) ids.push_back(id);
        }
    };
    switch (kind) {
    case EntityKind::Node: collect(nodes_); break;
    case EntityKind::Element: collect(elems_); break;
    case EntityKind::Keypoint: collect(kps_); break;
    case EntityKind::Line: collect(lines_); break;
    case EntityKind::Area: collect(areas_); break;
    }
    return ids;
}

bool ApdlInterpreter::entityExists(EntityKind kind, int id) const {
    switch (kind) {
    case EntityKind::Node: return nodes_.count(id) > 0;
    case EntityKind::Element: return elems_.count(id) > 0;
    case EntityKind::Keypoint: return kps_.count(id) > 0;
    case EntityKind::Line: return lines_.count(id) > 0;
    case EntityKind::Area: return areas_.count(id) > 0;
    }
    return false;
}

std::vector<int> ApdlInterpreter::entityList(EntityKind kind, const QStringList& f, int first, int second, int third,
                                             bool blankMeansAll) {
    const QString text = field(f, first);
    const QString upper = unquote(text).toUpper();
    if (text.isEmpty()) {
        if (blankMeansAll) return selectedIds(kind);
        throw ApdlError(QStringLiteral("缺少编号"));
    }
    if (upper == QStringLiteral("ALL")) {
        return selectedIds(kind);
    }
    if (upper == QStringLiteral("P51X") || upper == QStringLiteral("P")) {
        throw ApdlError(QStringLiteral("图形拾取（P51X）无法在命令流中重现"));
    }
    QString componentName = upper;
    if (const auto p = params_.constFind(upper); p != params_.constEnd() && p->kind == Param::Kind::Text) {
        componentName = p->text.trimmed().toUpper();
    }
    if (const auto it = components_.constFind(componentName); it != components_.constEnd()
        && (!params_.contains(upper) || params_.value(upper).kind == Param::Kind::Text)) {
        if (it->kind != kind) {
            throw ApdlError(QStringLiteral("组件 %1 的实体类型不符").arg(componentName));
        }
        std::vector<int> ids;
        for (int id : it->ids) {
            if (entityExists(kind, id)) ids.push_back(id);
        }
        return ids;
    }
    int a = integer(f, first);
    int b = (second >= 0 && !blank(f, second)) ? integer(f, second) : a;
    int inc = (third >= 0 && !blank(f, third)) ? std::abs(integer(f, third)) : 1;
    if (inc == 0) inc = 1;
    if (b < a) std::swap(a, b);
    std::vector<int> ids;
    for (long long id = a; id <= b; id += inc) {
        if (entityExists(kind, static_cast<int>(id))) ids.push_back(static_cast<int>(id));
    }
    return ids;
}

int ApdlInterpreter::ensureKpNode(int kp) {
    KpRec& k = kps_.at(kp);
    if (k.node > 0 && nodes_.count(k.node) > 0) {
        return k.node;
    }
    const int id = nextNodeId();
    nodes_[id] = NodeRec{k.x, true};
    k.node = id;
    return id;
}

Vec3 ApdlInterpreter::interpolateOnLine(const LineRec& line, double t) const {
    const Vec3 a = kpCoordinate(line.k1);
    const Vec3 b = kpCoordinate(line.k2);
    if (line.csys == 0 || csys_.count(line.csys) == 0 || coordSystem(line.csys).kind == 0) {
        return a + (b - a) * t;
    }
    Vec3 la = toLocal(a, line.csys);
    Vec3 lb = toLocal(b, line.csys);
    for (int c = 1; c < 3; ++c) {
        if (coordSystem(line.csys).kind == 2 && c == 2) break;
        double delta = lb(c) - la(c);
        while (delta > 180.0) delta -= 360.0;
        while (delta < -180.0) delta += 360.0;
        lb(c) = la(c) + delta;
        if (coordSystem(line.csys).kind == 1) break;
    }
    return toGlobal(la + (lb - la) * t, line.csys);
}

double ApdlInterpreter::lineLength(const LineRec& line) const {
    if (line.csys == 0) {
        return (kpCoordinate(line.k2) - kpCoordinate(line.k1)).norm();
    }
    double length = 0.0;
    Vec3 previous = interpolateOnLine(line, 0.0);
    for (int s = 1; s <= 32; ++s) {
        const Vec3 p = interpolateOnLine(line, s / 32.0);
        length += (p - previous).norm();
        previous = p;
    }
    return length;
}

int ApdlInterpreter::defaultDivisions(const LineRec& line, bool quadratic, std::optional<double> preferredSize) {
    if (line.ndiv > 0) return line.ndiv;
    const double length = lineLength(line);
    if (line.size > 0.0) return std::max(1, static_cast<int>(std::ceil(length / line.size - 1.0e-9)));
    if (esizeSize_ > 0.0) return std::max(1, static_cast<int>(std::ceil(length / esizeSize_ - 1.0e-9)));
    if (esizeDiv_ > 0) return esizeDiv_;
    if (preferredSize && *preferredSize > 0.0) {
        return std::max(1, static_cast<int>(std::lround(length / *preferredSize)));
    }
    ++defaultSizedLines_;
    return quadratic ? desizeMinH_ : desizeMinL_;
}

void ApdlInterpreter::ensureLineChain(int lineId, int divisions, bool quadratic) {
    LineRec& line = lines_.at(lineId);
    if (!line.nodes.empty()) {
        return;
    }
    const int n1 = ensureKpNode(line.k1);
    const int segments = quadratic ? 2 * divisions : divisions;
    std::vector<int> chain;
    chain.reserve(static_cast<std::size_t>(segments + 1));
    chain.push_back(n1);
    for (int s = 1; s < segments; ++s) {
        const int id = nextNodeId();
        nodes_[id] = NodeRec{interpolateOnLine(line, static_cast<double>(s) / segments), true};
        chain.push_back(id);
    }
    chain.push_back(ensureKpNode(line.k2));
    lines_.at(lineId).nodes = std::move(chain);
}

int ApdlInterpreter::addElement(int id, const std::vector<int>& nodeIds) {
    for (int n : nodeIds) {
        if (n != 0 && nodes_.count(n) == 0) {
            throw ApdlError(QStringLiteral("单元引用的节点 %1 不存在").arg(n));
        }
    }
    ElemRec rec;
    rec.attr = attr_;
    rec.nodes = nodeIds;
    elems_[id] = rec;
    lastElement_ = id;
    return id;
}

int ApdlInterpreter::findLine(int k1, int k2) const {
    for (const auto& [id, line] : lines_) {
        if ((line.k1 == k1 && line.k2 == k2) || (line.k1 == k2 && line.k2 == k1)) {
            return id;
        }
    }
    return 0;
}

int ApdlInterpreter::createLine(int k1, int k2, int csys) {
    if (kps_.count(k1) == 0 || kps_.count(k2) == 0) {
        throw ApdlError(QStringLiteral("关键点 %1 或 %2 不存在").arg(k1).arg(k2));
    }
    if (k1 == k2) {
        throw ApdlError(QStringLiteral("线的两个端点相同"));
    }
    const int id = lowestFree(lines_, numstrLine_);
    LineRec line;
    line.k1 = k1;
    line.k2 = k2;
    line.csys = csys_.count(csys) > 0 && coordSystem(csys).kind != 0 ? csys : 0;
    lines_[id] = line;
    return id;
}

void ApdlInterpreter::meshLines(const std::vector<int>& lineIds) {
    std::vector<int> todo;
    for (int id : lineIds) {
        if (lines_.count(id) > 0 && lines_.at(id).elems.empty()) {
            todo.push_back(id);
        }
    }
    std::sort(todo.begin(), todo.end());
    std::set<int> keypoints;
    for (int id : todo) {
        keypoints.insert(lines_.at(id).k1);
        keypoints.insert(lines_.at(id).k2);
    }
    for (int kp : keypoints) {
        ensureKpNode(kp);
    }
    for (int id : todo) {
        const LineRec& line = lines_.at(id);
        const Attr attr = line.latt.resolve(attr_);
        const auto et = ets_.find(attr.type);
        if (et == ets_.end()) {
            throw ApdlError(QStringLiteral("线 %1 的单元类型 %2 未定义").arg(id).arg(attr.type));
        }
        const bool quadratic = isQuadraticLineElement(et->second.name);
        if (line.nodes.empty()) {
            ensureLineChain(id, defaultDivisions(line, quadratic, std::nullopt), quadratic);
        }
        LineRec& meshed = lines_.at(id);
        const std::vector<int> chain = meshed.nodes;
        const bool useMidside = quadratic && chain.size() % 2 == 1 && chain.size() >= 3;
        const int step = useMidside ? 2 : 1;
        std::optional<Vec3> orientation;
        if (meshed.kb > 0 && kps_.count(meshed.kb) > 0) {
            orientation = kpCoordinate(meshed.kb) - kpCoordinate(meshed.k1);
        }
        for (std::size_t s = 0; s + static_cast<std::size_t>(step) < chain.size(); s += static_cast<std::size_t>(step)) {
            std::vector<int> elementNodes = {chain[s], chain[s + static_cast<std::size_t>(step)]};
            if (useMidside) {
                elementNodes.push_back(chain[s + 1]);
            }
            const int elemId = nextElemId();
            ElemRec rec;
            rec.attr = attr;
            rec.nodes = elementNodes;
            rec.line = id;
            rec.orientation = orientation;
            elems_[elemId] = rec;
            lastElement_ = elemId;
            meshed.elems.push_back(elemId);
        }
    }
}

// AMESH: mapped mesh when opposite edges of a four-sided area carry equal divisions (as ANSYS
// does), otherwise a free triangulation of the boundary chain with CGCS's membrane mesher.
void ApdlInterpreter::meshArea(int areaId) {
    AreaRec& area = areas_.at(areaId);
    if (area.meshed) {
        return;
    }
    const Attr attr = area.aatt.resolve(attr_);
    const std::size_t edgeCount = area.lines.size();
    if (edgeCount < 3 || area.kps.size() != edgeCount) {
        throw ApdlError(QStringLiteral("面 %1 的边界无法识别").arg(areaId));
    }
    // Divisions per edge: meshed lines keep theirs, sized lines follow LESIZE/ESIZE, the rest copy
    // the opposite edge or the average element size of this area.
    std::vector<int> divisions(edgeCount, 0);
    double knownLength = 0.0;
    int knownSegments = 0;
    for (std::size_t e = 0; e < edgeCount; ++e) {
        const LineRec& line = lines_.at(area.lines[e]);
        if (!line.nodes.empty()) {
            divisions[e] = static_cast<int>(line.nodes.size()) - 1;
        } else if (line.ndiv > 0 || line.size > 0.0 || esizeSize_ > 0.0 || esizeDiv_ > 0) {
            divisions[e] = defaultDivisions(line, false, std::nullopt);
        }
        if (divisions[e] > 0) {
            knownLength += lineLength(line);
            knownSegments += divisions[e];
        }
    }
    if (edgeCount == 4) {
        for (std::size_t e = 0; e < 4; ++e) {
            if (divisions[e] == 0 && divisions[(e + 2) % 4] > 0) {
                divisions[e] = divisions[(e + 2) % 4];
            }
        }
    }
    const std::optional<double> preferred = knownSegments > 0 ? std::optional<double>(knownLength / knownSegments) : std::nullopt;
    for (std::size_t e = 0; e < edgeCount; ++e) {
        if (divisions[e] == 0) {
            divisions[e] = defaultDivisions(lines_.at(area.lines[e]), false, preferred);
        }
        ensureLineChain(area.lines[e], divisions[e], false);
    }
    // Oriented boundary chains (each from area.kps[e] to area.kps[e+1]).
    std::vector<std::vector<int>> chains(edgeCount);
    for (std::size_t e = 0; e < edgeCount; ++e) {
        const LineRec& line = lines_.at(area.lines[e]);
        std::vector<int> chain = line.nodes;
        if (line.k1 != area.kps[e]) {
            std::reverse(chain.begin(), chain.end());
        }
        chains[e] = std::move(chain);
        divisions[e] = static_cast<int>(chains[e].size()) - 1;
    }
    auto addAreaElement = [&](const std::vector<int>& nodeIds) {
        const int elemId = nextElemId();
        ElemRec rec;
        rec.attr = attr;
        rec.nodes = nodeIds;
        rec.area = areaId;
        elems_[elemId] = rec;
        lastElement_ = elemId;
        areas_.at(areaId).elems.push_back(elemId);
    };
    if (edgeCount == 4 && divisions[0] == divisions[2] && divisions[1] == divisions[3]) {
        const int nu = divisions[0];
        const int nv = divisions[1];
        // grid(i,j): i along edge 0 (kp0->kp1), j along edge 3 reversed (kp0->kp3)
        std::vector<int> grid(static_cast<std::size_t>((nu + 1) * (nv + 1)), 0);
        auto at = [&](int i, int j) -> int& { return grid[static_cast<std::size_t>(j * (nu + 1) + i)]; };
        for (int i = 0; i <= nu; ++i) {
            at(i, 0) = chains[0][static_cast<std::size_t>(i)];
            at(i, nv) = chains[2][static_cast<std::size_t>(nu - i)];
        }
        for (int j = 0; j <= nv; ++j) {
            at(nu, j) = chains[1][static_cast<std::size_t>(j)];
            at(0, j) = chains[3][static_cast<std::size_t>(nv - j)];
        }
        const Vec3 p00 = nodeCoordinate(at(0, 0));
        const Vec3 p10 = nodeCoordinate(at(nu, 0));
        const Vec3 p11 = nodeCoordinate(at(nu, nv));
        const Vec3 p01 = nodeCoordinate(at(0, nv));
        for (int j = 1; j < nv; ++j) {
            for (int i = 1; i < nu; ++i) {
                const double u = static_cast<double>(i) / nu;
                const double v = static_cast<double>(j) / nv;
                const Vec3 bottom = nodeCoordinate(at(i, 0));
                const Vec3 top = nodeCoordinate(at(i, nv));
                const Vec3 left = nodeCoordinate(at(0, j));
                const Vec3 right = nodeCoordinate(at(nu, j));
                const Vec3 p = (1.0 - v) * bottom + v * top + (1.0 - u) * left + u * right
                               - ((1.0 - u) * (1.0 - v) * p00 + u * (1.0 - v) * p10 + u * v * p11 + (1.0 - u) * v * p01);
                const int id = nextNodeId();
                nodes_[id] = NodeRec{p, true};
                at(i, j) = id;
            }
        }
        for (int j = 0; j < nv; ++j) {
            for (int i = 0; i < nu; ++i) {
                const int a = at(i, j), b = at(i + 1, j), c = at(i + 1, j + 1), d = at(i, j + 1);
                if (mshape_ == 1) {
                    const bool acShorter = (nodeCoordinate(a) - nodeCoordinate(c)).squaredNorm()
                                           <= (nodeCoordinate(b) - nodeCoordinate(d)).squaredNorm();
                    if (acShorter) {
                        addAreaElement({a, b, c, c});
                        addAreaElement({a, c, d, d});
                    } else {
                        addAreaElement({a, b, d, d});
                        addAreaElement({b, c, d, d});
                    }
                } else {
                    addAreaElement({a, b, c, d});
                }
            }
        }
        areas_.at(areaId).meshed = true;
        return;
    }
    // Free mesh: boundary loop without duplicated corners.
    std::vector<int> loop;
    for (std::size_t e = 0; e < edgeCount; ++e) {
        loop.insert(loop.end(), chains[e].begin(), chains[e].end() - 1);
    }
    if (loop.size() == 3) {
        addAreaElement({loop[0], loop[1], loop[2], loop[2]});
        areas_.at(areaId).meshed = true;
        return;
    }
    std::vector<Vec3> points;
    points.reserve(loop.size());
    Vec3 centroid = Vec3::Zero();
    for (int n : loop) {
        points.push_back(nodeCoordinate(n));
        centroid += points.back();
    }
    centroid /= static_cast<double>(points.size());
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const Vec3& p : points) {
        const Eigen::Vector3d d(p(0) - centroid(0), p(1) - centroid(1), p(2) - centroid(2));
        covariance += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    const Eigen::Vector3d normal = solver.eigenvectors().col(0);
    const Eigen::Vector3d axisU = solver.eigenvectors().col(2);
    const Eigen::Vector3d axisV = normal.cross(axisU);
    std::vector<gt::model::MembraneMesherPoint2> boundary;
    std::vector<double> heights;
    double perimeter = 0.0;
    for (std::size_t k = 0; k < points.size(); ++k) {
        const Eigen::Vector3d d(points[k](0) - centroid(0), points[k](1) - centroid(1), points[k](2) - centroid(2));
        boundary.push_back({d.dot(axisU), d.dot(axisV)});
        heights.push_back(d.dot(normal));
        perimeter += (points[(k + 1) % points.size()] - points[k]).norm();
    }
    const double spacing = perimeter / static_cast<double>(points.size());
    ++areaFallbackMeshes_;
    bool meshed = false;
    if (std::unique_ptr<gt::model::IMembraneMesher> mesher = gt::model::createDefaultMembraneMesher()) {
        gt::model::MembraneMesherInput input;
        input.boundary = boundary;
        input.targetSpacing = spacing;
        input.parametricSurfaceExpressions = {"u", "v", "0"};
        gt::model::MembraneMesherOutput output;
        QString mesherError;
        if (mesher->build(input, &output, &mesherError) && !output.triangles.empty()) {
            // Every mesher boundary vertex must coincide with an existing boundary node.
            std::vector<int> nodeOfVertex(output.vertices.size(), 0);
            bool valid = true;
            const double tol = 1.0e-5 * spacing;
            for (std::size_t k = 0; k < output.vertices.size() && valid; ++k) {
                int match = -1;
                for (std::size_t b = 0; b < boundary.size(); ++b) {
                    if (std::hypot(output.vertices[k].x - boundary[b].x, output.vertices[k].y - boundary[b].y) <= tol) {
                        match = static_cast<int>(b);
                        break;
                    }
                }
                const bool onBoundary = output.boundaryVertexMask.size() == output.vertices.size() && output.boundaryVertexMask[k];
                if (match >= 0) {
                    nodeOfVertex[k] = loop[static_cast<std::size_t>(match)];
                } else if (onBoundary) {
                    valid = false;
                }
            }
            if (valid) {
                for (std::size_t k = 0; k < output.vertices.size(); ++k) {
                    if (nodeOfVertex[k] != 0) continue;
                    // Lift interior vertices with inverse-distance weighted boundary heights.
                    double weightSum = 0.0;
                    double height = 0.0;
                    for (std::size_t b = 0; b < boundary.size(); ++b) {
                        const double d2 = std::pow(output.vertices[k].x - boundary[b].x, 2.0) + std::pow(output.vertices[k].y - boundary[b].y, 2.0);
                        const double w = 1.0 / std::max(d2, 1.0e-24);
                        weightSum += w;
                        height += w * heights[b];
                    }
                    height /= weightSum;
                    const Eigen::Vector3d p = Eigen::Vector3d(centroid(0), centroid(1), centroid(2))
                                              + output.vertices[k].x * axisU + output.vertices[k].y * axisV + height * normal;
                    const int id = nextNodeId();
                    nodes_[id] = NodeRec{Vec3(p(0), p(1), p(2)), true};
                    nodeOfVertex[k] = id;
                }
                for (const auto& tri : output.triangles) {
                    addAreaElement({nodeOfVertex[static_cast<std::size_t>(tri[0])], nodeOfVertex[static_cast<std::size_t>(tri[1])],
                                    nodeOfVertex[static_cast<std::size_t>(tri[2])], nodeOfVertex[static_cast<std::size_t>(tri[2])]});
                }
                meshed = true;
            }
        }
    }
    if (!meshed) {
        // Ear clipping of the projected boundary polygon (no interior nodes).
        std::vector<int> order(boundary.size());
        for (std::size_t k = 0; k < order.size(); ++k) order[k] = static_cast<int>(k);
        double signedArea = 0.0;
        for (std::size_t k = 0; k < boundary.size(); ++k) {
            const auto& a = boundary[k];
            const auto& b = boundary[(k + 1) % boundary.size()];
            signedArea += a.x * b.y - b.x * a.y;
        }
        if (signedArea < 0.0) std::reverse(order.begin(), order.end());
        auto cross = [&](int o, int a, int b) {
            const auto& po = boundary[static_cast<std::size_t>(o)];
            const auto& pa = boundary[static_cast<std::size_t>(a)];
            const auto& pb = boundary[static_cast<std::size_t>(b)];
            return (pa.x - po.x) * (pb.y - po.y) - (pa.y - po.y) * (pb.x - po.x);
        };
        int guard = 0;
        while (order.size() > 3 && guard++ < 100000) {
            bool clipped = false;
            for (std::size_t k = 0; k < order.size(); ++k) {
                const int prev = order[(k + order.size() - 1) % order.size()];
                const int cur = order[k];
                const int nxt = order[(k + 1) % order.size()];
                if (cross(prev, cur, nxt) <= 0.0) continue;
                bool inside = false;
                for (int other : order) {
                    if (other == prev || other == cur || other == nxt) continue;
                    if (cross(prev, cur, other) >= 0.0 && cross(cur, nxt, other) >= 0.0 && cross(nxt, prev, other) >= 0.0) {
                        inside = true;
                        break;
                    }
                }
                if (inside) continue;
                addAreaElement({loop[static_cast<std::size_t>(prev)], loop[static_cast<std::size_t>(cur)],
                                loop[static_cast<std::size_t>(nxt)], loop[static_cast<std::size_t>(nxt)]});
                order.erase(order.begin() + static_cast<std::ptrdiff_t>(k));
                clipped = true;
                break;
            }
            if (!clipped) break;
        }
        if (order.size() == 3) {
            addAreaElement({loop[static_cast<std::size_t>(order[0])], loop[static_cast<std::size_t>(order[1])],
                            loop[static_cast<std::size_t>(order[2])], loop[static_cast<std::size_t>(order[2])]});
        } else {
            throw ApdlError(QStringLiteral("面 %1 无法划分网格").arg(areaId));
        }
    }
    areas_.at(areaId).meshed = true;
}

// ---------------------------------------------------------------------------------------------
// Renumbering (NUMMRG, NUMCMP, NUMOFF). Mappings may merge several ids into one.

namespace {
int mapped(const std::unordered_map<int, int>& mapping, int id) {
    const auto it = mapping.find(id);
    return it == mapping.end() ? id : it->second;
}

void mergeDofMap(std::map<int, DofValues>* map, const std::unordered_map<int, int>& mapping) {
    std::map<int, DofValues> result;
    for (const auto& [id, values] : *map) {
        DofValues& target = result[mapped(mapping, id)];
        const bool kept = mapped(mapping, id) == id;
        for (std::size_t d = 0; d < 6; ++d) {
            if (values[d] && (kept || !target[d])) target[d] = values[d];
        }
    }
    *map = std::move(result);
}

void remapIdList(std::vector<int>* ids, const std::unordered_map<int, int>& mapping) {
    for (int& id : *ids) id = mapped(mapping, id);
}
} // namespace

void ApdlInterpreter::remapNodes(const std::unordered_map<int, int>& mapping, bool merge) {
    if (mapping.empty()) {
        return;
    }
    std::map<int, NodeRec> nodes;
    for (const auto& [id, node] : nodes_) {
        const int target = mapped(mapping, id);
        if (merge && target != id) {
            continue;
        }
        nodes[target] = node;
    }
    nodes_.swap(nodes);
    for (auto& [id, elem] : elems_) {
        remapIdList(&elem.nodes, mapping);
    }
    for (auto& [id, kp] : kps_) {
        if (kp.node > 0) {
            kp.node = mapped(mapping, kp.node);
        }
    }
    for (auto& [id, line] : lines_) {
        remapIdList(&line.nodes, mapping);
    }
    mergeDofMap(&nodalD_, mapping);
    mergeDofMap(&nodalF_, mapping);
    for (LoadSnapshot& snapshot : snapshots_) {
        mergeDofMap(&snapshot.nodal, mapping);
    }
    for (Component& component : components_) {
        if (component.kind == EntityKind::Node) {
            remapIdList(&component.ids, mapping);
            std::sort(component.ids.begin(), component.ids.end());
            component.ids.erase(std::unique(component.ids.begin(), component.ids.end()), component.ids.end());
        }
    }
}

void ApdlInterpreter::remapElements(const std::unordered_map<int, int>& mapping, bool merge) {
    if (mapping.empty()) {
        return;
    }
    std::map<int, ElemRec> elems;
    for (const auto& [id, elem] : elems_) {
        const int target = mapped(mapping, id);
        if (merge && target != id) {
            continue;
        }
        elems[target] = elem;
    }
    elems_.swap(elems);
    auto remapUnique = [&mapping](std::vector<int>* ids) {
        remapIdList(ids, mapping);
        std::vector<int> unique;
        for (int id : *ids) {
            if (std::find(unique.begin(), unique.end(), id) == unique.end()) unique.push_back(id);
        }
        *ids = std::move(unique);
    };
    for (auto& [id, line] : lines_) remapUnique(&line.elems);
    for (auto& [id, area] : areas_) remapUnique(&area.elems);
    std::map<int, InitialStateRec> states;
    for (const auto& [id, state] : inistate_) {
        const int target = mapped(mapping, id);
        if (!merge || target == id || states.count(target) == 0) states[target] = state;
    }
    inistate_.swap(states);
    std::map<int, InitialStateRec> deleted;
    for (const auto& [id, state] : inistateDeleted_) deleted[mapped(mapping, id)] = state;
    inistateDeleted_.swap(deleted);
    std::set<int> skipped;
    for (int id : inistateRedefineSkipped_) skipped.insert(mapped(mapping, id));
    inistateRedefineSkipped_.swap(skipped);
    for (Component& component : components_) {
        if (component.kind == EntityKind::Element) remapUnique(&component.ids);
    }
    lastElement_ = mapped(mapping, lastElement_);
}

void ApdlInterpreter::remapKeypoints(const std::unordered_map<int, int>& mapping, bool merge) {
    if (mapping.empty()) {
        return;
    }
    std::map<int, KpRec> kps;
    for (const auto& [id, kp] : kps_) {
        const int target = mapped(mapping, id);
        if (merge && target != id) {
            continue;
        }
        kps[target] = kp;
    }
    kps_.swap(kps);
    for (auto& [id, line] : lines_) {
        line.k1 = mapped(mapping, line.k1);
        line.k2 = mapped(mapping, line.k2);
        if (line.kb > 0) line.kb = mapped(mapping, line.kb);
        if (line.ke > 0) line.ke = mapped(mapping, line.ke);
    }
    for (auto& [id, area] : areas_) remapIdList(&area.kps, mapping);
    mergeDofMap(&kpD_, mapping);
    mergeDofMap(&kpF_, mapping);
    for (LoadSnapshot& snapshot : snapshots_) mergeDofMap(&snapshot.keypoint, mapping);
    for (Component& component : components_) {
        if (component.kind == EntityKind::Keypoint) remapIdList(&component.ids, mapping);
    }
}

void ApdlInterpreter::remapLines(const std::unordered_map<int, int>& mapping) {
    if (mapping.empty()) {
        return;
    }
    std::map<int, LineRec> lines;
    for (const auto& [id, line] : lines_) lines[mapped(mapping, id)] = line;
    lines_.swap(lines);
    for (auto& [id, area] : areas_) remapIdList(&area.lines, mapping);
    std::map<int, DofValues> lineD;
    for (const auto& [id, values] : lineD_) lineD[mapped(mapping, id)] = values;
    lineD_.swap(lineD);
    for (auto& [id, elem] : elems_) {
        if (elem.line > 0) elem.line = mapped(mapping, elem.line);
    }
    for (Component& component : components_) {
        if (component.kind == EntityKind::Line) remapIdList(&component.ids, mapping);
    }
}

void ApdlInterpreter::remapAreas(const std::unordered_map<int, int>& mapping) {
    if (mapping.empty()) {
        return;
    }
    std::map<int, AreaRec> areas;
    for (const auto& [id, area] : areas_) areas[mapped(mapping, id)] = area;
    areas_.swap(areas);
    for (auto& [id, elem] : elems_) {
        if (elem.area > 0) elem.area = mapped(mapping, elem.area);
    }
    for (Component& component : components_) {
        if (component.kind == EntityKind::Area) remapIdList(&component.ids, mapping);
    }
}

namespace {
struct CellHash {
    std::size_t operator()(const std::array<long long, 3>& c) const noexcept {
        return std::hash<long long>()(c[0] * 73856093LL ^ c[1] * 19349663LL ^ c[2] * 83492791LL);
    }
};

// Coincident points (maximum coordinate difference <= tolerance) map to the lowest id.
template <typename Map>
std::unordered_map<int, int> coincidentMapping(const Map& map, double tolerance) {
    std::unordered_map<int, int> mapping;
    const double cell = std::max(tolerance, 1.0e-12);
    std::unordered_map<std::array<long long, 3>, std::vector<int>, CellHash> grid;
    for (const auto& [id, entity] : map) {
        if (!entity.sel) {
            continue;
        }
        const std::array<long long, 3> key = {static_cast<long long>(std::floor(entity.x(0) / cell)),
                                              static_cast<long long>(std::floor(entity.x(1) / cell)),
                                              static_cast<long long>(std::floor(entity.x(2) / cell))};
        int keep = 0;
        for (long long dx = -1; dx <= 1 && keep == 0; ++dx) {
            for (long long dy = -1; dy <= 1 && keep == 0; ++dy) {
                for (long long dz = -1; dz <= 1 && keep == 0; ++dz) {
                    const auto it = grid.find({key[0] + dx, key[1] + dy, key[2] + dz});
                    if (it == grid.end()) continue;
                    for (int candidate : it->second) {
                        if (distanceChebyshev(map.at(candidate).x, entity.x) <= tolerance) {
                            keep = candidate;
                            break;
                        }
                    }
                }
            }
        }
        if (keep > 0) {
            mapping[id] = keep;
        } else {
            grid[key].push_back(id);
        }
    }
    return mapping;
}
} // namespace

void ApdlInterpreter::mergeNodes(double tolerance) {
    const std::unordered_map<int, int> mapping = coincidentMapping(nodes_, tolerance);
    mergedNodeCount_ += static_cast<int>(mapping.size());
    remapNodes(mapping, true);
}

void ApdlInterpreter::mergeKeypoints(double tolerance) {
    const std::unordered_map<int, int> mapping = coincidentMapping(kps_, tolerance);
    remapKeypoints(mapping, true);
}

void ApdlInterpreter::mergeElements() {
    std::map<std::vector<int>, int> seen;
    std::unordered_map<int, int> mapping;
    for (const auto& [id, elem] : elems_) {
        if (!elem.sel) continue;
        std::vector<int> key = elem.nodes;
        std::sort(key.begin(), key.end());
        key.insert(key.begin(), {elem.attr.type, elem.attr.mat, elem.attr.real, elem.attr.secnum});
        const auto [it, inserted] = seen.emplace(std::move(key), id);
        if (!inserted) mapping[id] = it->second;
    }
    remapElements(mapping, true);
}

void ApdlInterpreter::compressNumbers(EntityKind kind) {
    std::unordered_map<int, int> mapping;
    auto build = [&mapping](const auto& map) {
        int next = 1;
        for (const auto& [id, entity] : map) {
            (void)entity;
            if (id != next) mapping[id] = next;
            ++next;
        }
    };
    switch (kind) {
    case EntityKind::Node: build(nodes_); remapNodes(mapping, false); break;
    case EntityKind::Element: build(elems_); remapElements(mapping, false); break;
    case EntityKind::Keypoint: build(kps_); remapKeypoints(mapping, false); break;
    case EntityKind::Line: build(lines_); remapLines(mapping); break;
    case EntityKind::Area: build(areas_); remapAreas(mapping); break;
    }
}

void ApdlInterpreter::offsetNumbers(EntityKind kind, int offset) {
    if (offset == 0) return;
    std::unordered_map<int, int> mapping;
    auto build = [&](const auto& map) {
        for (const auto& [id, entity] : map) {
            (void)entity;
            if (id + offset <= 0) throw ApdlError(QStringLiteral("NUMOFF 偏移后编号非正"));
            mapping[id] = id + offset;
        }
    };
    switch (kind) {
    case EntityKind::Node: build(nodes_); remapNodes(mapping, false); break;
    case EntityKind::Element: build(elems_); remapElements(mapping, false); break;
    case EntityKind::Keypoint: build(kps_); remapKeypoints(mapping, false); break;
    case EntityKind::Line: build(lines_); remapLines(mapping); break;
    case EntityKind::Area: build(areas_); remapAreas(mapping); break;
    }
}

// ---------------------------------------------------------------------------------------------
// Selection

template <typename Map, typename Pred>
void ApdlInterpreter::applySelection(Map& map, const QString& typeIn, Pred pred) {
    const QString type = typeIn.isEmpty() ? QStringLiteral("S") : typeIn;
    if (type == QStringLiteral("S")) {
        for (auto& [id, e] : map) e.sel = pred(id, e);
    } else if (type == QStringLiteral("R")) {
        for (auto& [id, e] : map) if (e.sel) e.sel = pred(id, e);
    } else if (type == QStringLiteral("A")) {
        for (auto& [id, e] : map) if (!e.sel) e.sel = pred(id, e);
    } else if (type == QStringLiteral("U")) {
        for (auto& [id, e] : map) if (e.sel && pred(id, e)) e.sel = false;
    } else if (type == QStringLiteral("ALL")) {
        for (auto& [id, e] : map) e.sel = true;
    } else if (type == QStringLiteral("NONE")) {
        for (auto& [id, e] : map) e.sel = false;
    } else if (type == QStringLiteral("INVE")) {
        for (auto& [id, e] : map) e.sel = !e.sel;
    } else if (type != QStringLiteral("STAT")) {
        throw ApdlError(QStringLiteral("未知选择类型 %1").arg(type));
    }
}

namespace {
QString entityItemName(EntityKind kind) {
    switch (kind) {
    case EntityKind::Node: return QStringLiteral("NODE");
    case EntityKind::Element: return QStringLiteral("ELEM");
    case EntityKind::Keypoint: return QStringLiteral("KP");
    case EntityKind::Line: return QStringLiteral("LINE");
    case EntityKind::Area: return QStringLiteral("AREA");
    }
    return QString();
}

std::optional<EntityKind> entityKindFromLabel(const QString& label) {
    if (label == QStringLiteral("NODE")) return EntityKind::Node;
    if (label == QStringLiteral("ELEM") || label == QStringLiteral("ELEMENT")) return EntityKind::Element;
    if (label == QStringLiteral("KP") || label == QStringLiteral("KPOI")) return EntityKind::Keypoint;
    if (label == QStringLiteral("LINE")) return EntityKind::Line;
    if (label == QStringLiteral("AREA")) return EntityKind::Area;
    return std::nullopt;
}

bool inIdRange(int id, double vmin, double vmax, int vinc) {
    if (id < vmin - 0.5 || id > vmax + 0.5) return false;
    return vinc <= 1 || (static_cast<long long>(std::llround(id - vmin)) % vinc) == 0;
}
} // namespace

void ApdlInterpreter::cmdSelect(EntityKind kind, const QStringList& f) {
    const QString type = label(f, 1).isEmpty() ? QStringLiteral("S") : label(f, 1);
    auto selectAll = [&](auto& map) { applySelection(map, type, [](int, const auto&) { return true; }); };
    auto dispatchSelect = [&](auto pred) {
        switch (kind) {
        case EntityKind::Node: applySelection(nodes_, type, pred); break;
        case EntityKind::Element: applySelection(elems_, type, pred); break;
        case EntityKind::Keypoint: applySelection(kps_, type, pred); break;
        case EntityKind::Line: applySelection(lines_, type, pred); break;
        case EntityKind::Area: applySelection(areas_, type, pred); break;
        }
    };
    if (type == QStringLiteral("ALL") || type == QStringLiteral("NONE") || type == QStringLiteral("INVE")
        || type == QStringLiteral("STAT")) {
        switch (kind) {
        case EntityKind::Node: selectAll(nodes_); break;
        case EntityKind::Element: selectAll(elems_); break;
        case EntityKind::Keypoint: selectAll(kps_); break;
        case EntityKind::Line: selectAll(lines_); break;
        case EntityKind::Area: selectAll(areas_); break;
        }
        return;
    }
    QString item = label(f, 2);
    const QString defaultItem = entityItemName(kind);
    if (item.isEmpty()) item = defaultItem;
    if (item == defaultItem || (kind == EntityKind::Keypoint && item == QStringLiteral("KPOI"))) {
        const QString vminText = unquote(field(f, 4)).toUpper();
        if (vminText.isEmpty() || vminText == QStringLiteral("ALL")) {
            dispatchSelect([](int, const auto&) { return true; });
            return;
        }
        if (components_.contains(vminText) && !params_.contains(vminText)) {
            const Component& component = components_[vminText];
            if (component.kind != kind) throw ApdlError(QStringLiteral("组件 %1 的实体类型不符").arg(vminText));
            const std::set<int> members(component.ids.begin(), component.ids.end());
            dispatchSelect([&members](int id, const auto&) { return members.count(id) > 0; });
            return;
        }
        const double vmin = number(f, 4);
        const double vmax = blank(f, 5) ? vmin : number(f, 5);
        const int vinc = blank(f, 6) ? 1 : std::max(1, std::abs(integer(f, 6)));
        dispatchSelect([=](int id, const auto&) { return inIdRange(id, std::min(vmin, vmax), std::max(vmin, vmax), vinc); });
        return;
    }
    if (item == QStringLiteral("LOC")) {
        const QString comp = label(f, 3);
        const int c = comp == QStringLiteral("X") ? 0 : (comp == QStringLiteral("Y") ? 1 : (comp == QStringLiteral("Z") ? 2 : -1));
        if (c < 0) throw ApdlError(QStringLiteral("LOC 选择需要 X/Y/Z 分量"));
        const double a = number(f, 4);
        const double b = blank(f, 5) ? a : number(f, 5);
        const double vmin = std::min(a, b);
        const double vmax = std::max(a, b);
        const double tol = selectTolerance(vmin, vmax);
        auto inside = [&](const Vec3& global) {
            const double value = toLocal(global, activeCsys_)(c);
            return value >= vmin - tol && value <= vmax + tol;
        };
        switch (kind) {
        case EntityKind::Node: applySelection(nodes_, type, [&](int, const NodeRec& n) { return inside(n.x); }); break;
        case EntityKind::Keypoint: applySelection(kps_, type, [&](int, const KpRec& k) { return inside(k.x); }); break;
        case EntityKind::Element:
            applySelection(elems_, type, [&](int, const ElemRec& e) {
                Vec3 c0 = Vec3::Zero();
                int count = 0;
                for (int n : e.nodes) {
                    if (nodes_.count(n)) { c0 += nodes_.at(n).x; ++count; }
                }
                return count > 0 && inside(c0 / count);
            });
            break;
        case EntityKind::Line:
            applySelection(lines_, type, [&](int, const LineRec& l) { return inside(interpolateOnLine(l, 0.5)); });
            break;
        case EntityKind::Area:
            applySelection(areas_, type, [&](int, const AreaRec& ar) {
                Vec3 c0 = Vec3::Zero();
                for (int k : ar.kps) c0 += kpCoordinate(k);
                return !ar.kps.empty() && inside(c0 / static_cast<double>(ar.kps.size()));
            });
            break;
        }
        return;
    }
    static const QSet<QString> attributeItems = {QStringLiteral("TYPE"), QStringLiteral("MAT"), QStringLiteral("REAL"),
                                                 QStringLiteral("ESYS"), QStringLiteral("SEC"), QStringLiteral("SECN")};
    if (attributeItems.contains(item) && kind != EntityKind::Node && kind != EntityKind::Keypoint) {
        const double a = number(f, 4);
        const double b = blank(f, 5) ? a : number(f, 5);
        const int vinc = blank(f, 6) ? 1 : std::max(1, std::abs(integer(f, 6)));
        auto pick = [&item](const Attr& attr) {
            if (item == QStringLiteral("TYPE")) return attr.type;
            if (item == QStringLiteral("MAT")) return attr.mat;
            if (item == QStringLiteral("REAL")) return attr.real;
            if (item == QStringLiteral("ESYS")) return attr.esys;
            return attr.secnum;
        };
        auto optionalPick = [&item](const OptionalAttr& attr) {
            std::optional<int> v;
            if (item == QStringLiteral("TYPE")) v = attr.type;
            else if (item == QStringLiteral("MAT")) v = attr.mat;
            else if (item == QStringLiteral("REAL")) v = attr.real;
            else if (item == QStringLiteral("ESYS")) v = attr.esys;
            else v = attr.secnum;
            return v.value_or(0);
        };
        const double lo = std::min(a, b);
        const double hi = std::max(a, b);
        if (kind == EntityKind::Element) {
            applySelection(elems_, type, [&](int, const ElemRec& e) { return inIdRange(pick(e.attr), lo, hi, vinc); });
        } else if (kind == EntityKind::Line) {
            applySelection(lines_, type, [&](int, const LineRec& l) { return inIdRange(optionalPick(l.latt), lo, hi, vinc); });
        } else {
            applySelection(areas_, type, [&](int, const AreaRec& ar) { return inIdRange(optionalPick(ar.aatt), lo, hi, vinc); });
        }
        return;
    }
    if (kind == EntityKind::Element && item == QStringLiteral("ENAME")) {
        const QString raw = label(f, 4);
        bool numeric = false;
        const int number = raw.toInt(&numeric);
        const QString wanted = numeric ? elementNameForNumber(number) : raw;
        applySelection(elems_, type, [&](int, const ElemRec& e) {
            const auto et = ets_.find(e.attr.type);
            return et != ets_.end() && et->second.name == wanted;
        });
        return;
    }
    if (kind == EntityKind::Line && item == QStringLiteral("LENGTH")) {
        const double a = number(f, 4);
        const double b = blank(f, 5) ? a : number(f, 5);
        const double lo = std::min(a, b);
        const double hi = std::max(a, b);
        const double tol = selectTolerance(lo, hi);
        applySelection(lines_, type, [&](int, const LineRec& l) {
            const double length = lineLength(l);
            return length >= lo - tol && length <= hi + tol;
        });
        return;
    }
    throw ApdlError(QStringLiteral("不支持的选择条件 %1").arg(item));
}

void ApdlInterpreter::cmdLinkedSelect(const QString& name, const QStringList& f) {
    const QString type = label(f, 1).isEmpty() ? QStringLiteral("S") : label(f, 1);
    std::set<int> members;
    if (name == QStringLiteral("NSLE")) {
        for (const auto& [id, e] : elems_) if (e.sel) members.insert(e.nodes.begin(), e.nodes.end());
        applySelection(nodes_, type, [&](int id, const NodeRec&) { return members.count(id) > 0; });
    } else if (name == QStringLiteral("ESLN")) {
        const bool all = integer(f, 2, 0) == 1;
        applySelection(elems_, type, [&](int, const ElemRec& e) {
            int selected = 0;
            int total = 0;
            for (int n : e.nodes) {
                if (n <= 0) continue;
                ++total;
                const auto it = nodes_.find(n);
                if (it != nodes_.end() && it->second.sel) ++selected;
            }
            return all ? (total > 0 && selected == total) : selected > 0;
        });
    } else if (name == QStringLiteral("NSLK")) {
        for (const auto& [id, k] : kps_) if (k.sel && k.node > 0) members.insert(k.node);
        applySelection(nodes_, type, [&](int id, const NodeRec&) { return members.count(id) > 0; });
    } else if (name == QStringLiteral("KSLN")) {
        applySelection(kps_, type, [&](int, const KpRec& k) {
            const auto it = nodes_.find(k.node);
            return k.node > 0 && it != nodes_.end() && it->second.sel;
        });
    } else if (name == QStringLiteral("NSLL")) {
        const bool withEnds = integer(f, 2, 0) == 1;
        for (const auto& [id, l] : lines_) {
            if (!l.sel || l.nodes.empty()) continue;
            for (std::size_t k = withEnds ? 0 : 1; k + (withEnds ? 0 : 1) < l.nodes.size(); ++k) members.insert(l.nodes[k]);
        }
        applySelection(nodes_, type, [&](int id, const NodeRec&) { return members.count(id) > 0; });
    } else if (name == QStringLiteral("ESLL")) {
        for (const auto& [id, l] : lines_) if (l.sel) members.insert(l.elems.begin(), l.elems.end());
        applySelection(elems_, type, [&](int id, const ElemRec&) { return members.count(id) > 0; });
    } else if (name == QStringLiteral("KSLL")) {
        for (const auto& [id, l] : lines_) if (l.sel) { members.insert(l.k1); members.insert(l.k2); }
        applySelection(kps_, type, [&](int id, const KpRec&) { return members.count(id) > 0; });
    } else if (name == QStringLiteral("LSLK")) {
        const bool all = integer(f, 2, 0) == 1;
        applySelection(lines_, type, [&](int, const LineRec& l) {
            const bool s1 = kps_.count(l.k1) && kps_.at(l.k1).sel;
            const bool s2 = kps_.count(l.k2) && kps_.at(l.k2).sel;
            return all ? (s1 && s2) : (s1 || s2);
        });
    } else if (name == QStringLiteral("LSLA")) {
        for (const auto& [id, a] : areas_) if (a.sel) members.insert(a.lines.begin(), a.lines.end());
        applySelection(lines_, type, [&](int id, const LineRec&) { return members.count(id) > 0; });
    } else if (name == QStringLiteral("ASLL")) {
        const bool all = integer(f, 2, 0) == 1;
        applySelection(areas_, type, [&](int, const AreaRec& a) {
            int selected = 0;
            for (int l : a.lines) if (lines_.count(l) && lines_.at(l).sel) ++selected;
            return all ? selected == static_cast<int>(a.lines.size()) : selected > 0;
        });
    } else if (name == QStringLiteral("ESLA")) {
        for (const auto& [id, a] : areas_) if (a.sel) members.insert(a.elems.begin(), a.elems.end());
        applySelection(elems_, type, [&](int id, const ElemRec&) { return members.count(id) > 0; });
    } else if (name == QStringLiteral("NSLA")) {
        const bool withBoundary = integer(f, 2, 0) == 1;
        std::set<int> boundary;
        for (const auto& [id, a] : areas_) {
            if (!a.sel) continue;
            for (int e : a.elems) if (elems_.count(e)) members.insert(elems_.at(e).nodes.begin(), elems_.at(e).nodes.end());
            for (int l : a.lines) if (lines_.count(l)) boundary.insert(lines_.at(l).nodes.begin(), lines_.at(l).nodes.end());
        }
        applySelection(nodes_, type, [&](int id, const NodeRec&) {
            return members.count(id) > 0 && (withBoundary || boundary.count(id) == 0);
        });
    }
}

// ---------------------------------------------------------------------------------------------
// Geometry and mesh commands

void ApdlInterpreter::cmdNode(const QStringList& f) {
    int id = integer(f, 1, 0);
    if (id <= 0) id = nextNodeId();
    nodes_[id] = NodeRec{toGlobal(Vec3(number(f, 2), number(f, 3), number(f, 4)), activeCsys_), true};
}

void ApdlInterpreter::cmdNgen(const QStringList& f) {
    const int itime = integer(f, 1, 2);
    const int inc = integer(f, 2, 0);
    if (inc == 0) throw ApdlError(QStringLiteral("NGEN 的 INC 为 0"));
    const std::vector<int> source = entityList(EntityKind::Node, f, 3, 4, 5);
    const Vec3 d(number(f, 6), number(f, 7), number(f, 8));
    for (int k = 1; k < itime; ++k) {
        for (int n : source) {
            const Vec3 local = toLocal(nodes_.at(n).x, activeCsys_) + static_cast<double>(k) * d;
            nodes_[n + k * inc] = NodeRec{toGlobal(local, activeCsys_), true};
        }
    }
}

void ApdlInterpreter::cmdFill(const QStringList& f) {
    if (blank(f, 1) || blank(f, 2)) throw ApdlError(QStringLiteral("FILL 需要 NODE1 与 NODE2"));
    const int n1 = integer(f, 1);
    const int n2 = integer(f, 2);
    const int nfill = blank(f, 3) ? std::abs(n2 - n1) - 1 : integer(f, 3);
    if (nfill <= 0) return;
    int ninc = blank(f, 5) ? (n2 - n1) / (nfill + 1) : integer(f, 5);
    if (ninc == 0) ninc = 1;
    const int nstrt = blank(f, 4) ? n1 + ninc : integer(f, 4);
    const int itime = std::max(1, integer(f, 6, 1));
    const int inc = integer(f, 7, 1);
    for (int t = 0; t < itime; ++t) {
        const Vec3 a = toLocal(nodeCoordinate(n1 + t * inc), activeCsys_);
        const Vec3 b = toLocal(nodeCoordinate(n2 + t * inc), activeCsys_);
        for (int i = 1; i <= nfill; ++i) {
            const double s = static_cast<double>(i) / (nfill + 1);
            nodes_[nstrt + (i - 1) * ninc + t * inc] = NodeRec{toGlobal(a + (b - a) * s, activeCsys_), true};
        }
    }
}

void ApdlInterpreter::cmdElement(const QStringList& f, bool explicitId) {
    const int first = explicitId ? 2 : 1;
    std::vector<int> nodeIds;
    int lastNonBlank = -1;
    for (int i = first; i < first + 8 && i < f.size(); ++i) {
        if (!blank(f, i)) lastNonBlank = i;
    }
    for (int i = first; i <= lastNonBlank; ++i) {
        nodeIds.push_back(blank(f, i) ? 0 : integer(f, i));
    }
    if (nodeIds.empty()) throw ApdlError(QStringLiteral("单元没有节点"));
    int id = explicitId ? integer(f, 1, 0) : 0;
    if (id <= 0) id = nextElemId();
    addElement(id, nodeIds);
}

void ApdlInterpreter::cmdEgen(const QStringList& f) {
    const int itime = integer(f, 1, 2);
    const int ninc = integer(f, 2, 0);
    const std::vector<int> source = entityList(EntityKind::Element, f, 3, 4, 5);
    const int minc = integer(f, 6, 0), tinc = integer(f, 7, 0), rinc = integer(f, 8, 0), cinc = integer(f, 9, 0), sinc = integer(f, 10, 0);
    const Vec3 d(number(f, 11), number(f, 12), number(f, 13));
    const bool shift = d.squaredNorm() > 0.0;
    for (int k = 1; k < itime; ++k) {
        for (int e : source) {
            const ElemRec original = elems_.at(e);
            ElemRec copy = original;
            for (int& n : copy.nodes) {
                if (n <= 0) continue;
                const int target = n + k * ninc;
                if (nodes_.count(target) == 0) {
                    if (!shift) throw ApdlError(QStringLiteral("EGEN 生成单元所需的节点 %1 不存在").arg(target));
                    const Vec3 local = toLocal(nodes_.at(n).x, activeCsys_) + static_cast<double>(k) * d;
                    nodes_[target] = NodeRec{toGlobal(local, activeCsys_), true};
                }
                n = target;
            }
            copy.attr.mat += k * minc;
            copy.attr.type += k * tinc;
            copy.attr.real += k * rinc;
            copy.attr.esys += k * cinc;
            copy.attr.secnum += k * sinc;
            copy.line = 0;
            copy.area = 0;
            copy.sel = true;
            const int id = nextElemId();
            elems_[id] = copy;
            lastElement_ = id;
        }
    }
}

void ApdlInterpreter::cmdEmodif(const QStringList& f) {
    const std::vector<int> targets = entityList(EntityKind::Element, f, 1, -1, -1, false);
    const QString stloc = label(f, 2);
    for (int id : targets) {
        ElemRec& e = elems_.at(id);
        if (stloc.isEmpty() || stloc == QStringLiteral("0")) {
            e.attr = attr_;
        } else if (stloc == QStringLiteral("MAT") || stloc == QStringLiteral("-1")) {
            e.attr.mat = integer(f, 3);
        } else if (stloc == QStringLiteral("TYPE") || stloc == QStringLiteral("-2")) {
            e.attr.type = integer(f, 3);
        } else if (stloc == QStringLiteral("REAL") || stloc == QStringLiteral("-3")) {
            e.attr.real = integer(f, 3);
        } else if (stloc == QStringLiteral("ESYS") || stloc == QStringLiteral("-4")) {
            e.attr.esys = integer(f, 3);
        } else if (stloc == QStringLiteral("SECNUM") || stloc == QStringLiteral("SECN") || stloc == QStringLiteral("-5")) {
            e.attr.secnum = integer(f, 3);
        } else {
            const int position = integer(f, 2);
            if (position < 1) throw ApdlError(QStringLiteral("EMODIF 节点位置无效"));
            for (int i = 3; i < f.size(); ++i) {
                if (blank(f, i)) continue;
                const std::size_t slot = static_cast<std::size_t>(position - 1 + (i - 3));
                if (e.nodes.size() <= slot) e.nodes.resize(slot + 1, 0);
                const int node = integer(f, i);
                if (node > 0 && nodes_.count(node) == 0) throw ApdlError(QStringLiteral("节点 %1 不存在").arg(node));
                e.nodes[slot] = node;
            }
        }
    }
}

void ApdlInterpreter::cmdKeypoint(const QStringList& f) {
    int id = integer(f, 1, 0);
    if (id <= 0) id = lowestFree(kps_, numstrKp_);
    KpRec& kp = kps_[id];
    kp.x = toGlobal(Vec3(number(f, 2), number(f, 3), number(f, 4)), activeCsys_);
    kp.sel = true;
}

void ApdlInterpreter::cmdKgen(const QStringList& f) {
    const int itime = integer(f, 1, 2);
    const std::vector<int> source = entityList(EntityKind::Keypoint, f, 2, 3, 4);
    const Vec3 d(number(f, 5), number(f, 6), number(f, 7));
    const int kinc = integer(f, 8, 0);
    const bool move = integer(f, 10, 0) == 1;
    for (int k = 1; k < itime; ++k) {
        for (int p : source) {
            const Vec3 local = toLocal(kps_.at(p).x, activeCsys_) + static_cast<double>(k) * d;
            const Vec3 global = toGlobal(local, activeCsys_);
            if (move) {
                kps_.at(p).x = global;
                continue;
            }
            const int id = kinc != 0 ? p + k * kinc : lowestFree(kps_, numstrKp_);
            KpRec& kp = kps_[id];
            kp.x = global;
            kp.sel = true;
        }
    }
}

void ApdlInterpreter::cmdKfill(const QStringList& f) {
    const int p1 = integer(f, 1);
    const int p2 = integer(f, 2);
    const int nfill = blank(f, 3) ? std::abs(p2 - p1) - 1 : integer(f, 3);
    if (nfill <= 0) return;
    const int nstrt = blank(f, 4) ? p1 + 1 : integer(f, 4);
    const int ninc = blank(f, 5) ? 1 : integer(f, 5);
    const Vec3 a = toLocal(kpCoordinate(p1), activeCsys_);
    const Vec3 b = toLocal(kpCoordinate(p2), activeCsys_);
    for (int i = 1; i <= nfill; ++i) {
        KpRec& kp = kps_[nstrt + (i - 1) * ninc];
        kp.x = toGlobal(a + (b - a) * (static_cast<double>(i) / (nfill + 1)), activeCsys_);
        kp.sel = true;
    }
}

void ApdlInterpreter::cmdLine(const QStringList& f, bool straight) {
    const int id = createLine(integer(f, 1), integer(f, 2), straight ? 0 : activeCsys_);
    if (!straight) {
        const std::optional<int> ndiv = optInteger(f, 3);
        if (ndiv && *ndiv > 0) lines_.at(id).ndiv = *ndiv;
        for (int i = 5; i <= 10; ++i) {
            if (!blank(f, i)) {
                note(QStringLiteral("line-tangent"), QStringLiteral("L 命令的端部切向（XV/YV/ZV）被忽略，线按直线（或当前柱/球坐标系中的弧线）生成。"));
                break;
            }
        }
    }
}

void ApdlInterpreter::cmdLdiv(const QStringList& f) {
    const int lineId = integer(f, 1);
    if (lines_.count(lineId) == 0) throw ApdlError(QStringLiteral("线 %1 不存在").arg(lineId));
    for (const auto& [id, area] : areas_) {
        if (std::find(area.lines.begin(), area.lines.end(), lineId) != area.lines.end()) {
            throw ApdlError(QStringLiteral("不支持分割已用于面的线 %1").arg(lineId));
        }
    }
    LineRec original = lines_.at(lineId);
    if (!original.nodes.empty()) throw ApdlError(QStringLiteral("线 %1 已划分网格，不能 LDIV").arg(lineId));
    const int ndiv = std::max(2, integer(f, 4, 2));
    const double ratio = ndiv == 2 && !blank(f, 2) ? number(f, 2) : 0.5;
    std::vector<int> points = {original.k1};
    for (int i = 1; i < ndiv; ++i) {
        const double t = ndiv == 2 ? ratio : static_cast<double>(i) / ndiv;
        const int kp = lowestFree(kps_, numstrKp_);
        kps_[kp].x = interpolateOnLine(original, t);
        points.push_back(kp);
    }
    points.push_back(original.k2);
    lines_.at(lineId).k2 = points[1];
    lines_.at(lineId).ndiv = 0;
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        const int id = createLine(points[i], points[i + 1], original.csys);
        lines_.at(id).latt = original.latt;
    }
}

void ApdlInterpreter::cmdArea(const QStringList& f) {
    std::vector<int> points;
    for (int i = 1; i < f.size(); ++i) {
        if (blank(f, i)) continue;
        const int kp = integer(f, i);
        if (kps_.count(kp) == 0) throw ApdlError(QStringLiteral("关键点 %1 不存在").arg(kp));
        if (points.empty() || points.back() != kp) points.push_back(kp);
    }
    while (points.size() > 1 && points.back() == points.front()) points.pop_back();
    if (points.size() < 3) throw ApdlError(QStringLiteral("A 命令至少需要 3 个不同的关键点"));
    AreaRec area;
    area.kps = points;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const int a = points[i];
        const int b = points[(i + 1) % points.size()];
        int line = findLine(a, b);
        if (line == 0) line = createLine(a, b, activeCsys_);
        area.lines.push_back(line);
    }
    areas_[lowestFree(areas_, numstrArea_)] = area;
}

void ApdlInterpreter::cmdAreaFromLines(const QStringList& f) {
    std::vector<int> lineIds;
    const QString first = label(f, 1);
    if (first == QStringLiteral("ALL") || components_.contains(first)) {
        lineIds = entityList(EntityKind::Line, f, 1);
    } else {
        for (int i = 1; i < f.size(); ++i) {
            if (!blank(f, i)) lineIds.push_back(integer(f, i));
        }
    }
    if (lineIds.size() < 3) throw ApdlError(QStringLiteral("AL 至少需要 3 条线"));
    std::vector<int> remaining(lineIds.begin() + 1, lineIds.end());
    AreaRec area;
    const LineRec& start = lines_.at(lineIds.front());
    area.lines.push_back(lineIds.front());
    area.kps.push_back(start.k1);
    int current = start.k2;
    while (!remaining.empty()) {
        auto it = std::find_if(remaining.begin(), remaining.end(), [&](int l) {
            const LineRec& line = lines_.at(l);
            return line.k1 == current || line.k2 == current;
        });
        if (it == remaining.end()) throw ApdlError(QStringLiteral("AL 的线不能首尾相连"));
        const LineRec& line = lines_.at(*it);
        area.kps.push_back(current);
        area.lines.push_back(*it);
        current = line.k1 == current ? line.k2 : line.k1;
        remaining.erase(it);
    }
    if (current != area.kps.front()) throw ApdlError(QStringLiteral("AL 的线没有闭合"));
    areas_[lowestFree(areas_, numstrArea_)] = area;
}

void ApdlInterpreter::cmdLesize(const QStringList& f) {
    const std::vector<int> ids = entityList(EntityKind::Line, f, 1, -1, -1, false);
    const std::optional<double> size = optNumber(f, 2);
    const std::optional<int> ndiv = optInteger(f, 4);
    const std::optional<double> space = optNumber(f, 5);
    for (int id : ids) {
        LineRec& line = lines_.at(id);
        if (ndiv && *ndiv > 0) {
            line.ndiv = *ndiv;
            line.size = 0.0;
        } else if (size && *size > 0.0) {
            line.size = *size;
            line.ndiv = 0;
        }
    }
    if (space && *space != 0.0 && std::abs(*space - 1.0) > 1.0e-12) {
        note(QStringLiteral("lesize-space"), QStringLiteral("LESIZE 的 SPACE（非均匀间距）被忽略，线按等分划分。"));
    }
    if (!blank(f, 3) && number(f, 3) != 0.0) {
        note(QStringLiteral("lesize-angle"), QStringLiteral("LESIZE 的 ANGSIZ（按角度划分曲线）被忽略。"));
    }
}

void ApdlInterpreter::cmdLatt(const QStringList& f) {
    const std::optional<int> mat = optInteger(f, 1), real = optInteger(f, 2), type = optInteger(f, 3), esys = optInteger(f, 4);
    const std::optional<int> kb = optInteger(f, 5), ke = optInteger(f, 6), sec = optInteger(f, 7);
    for (auto& [id, line] : lines_) {
        if (!line.sel) continue;
        if (mat) line.latt.mat = *mat;
        if (real) line.latt.real = *real;
        if (type) line.latt.type = *type;
        if (esys) line.latt.esys = *esys;
        if (sec) line.latt.secnum = *sec;
        if (kb) line.kb = *kb;
        if (ke) line.ke = *ke;
    }
    if (ke && kb && *ke != *kb && *ke > 0) {
        note(QStringLiteral("latt-ke"), QStringLiteral("LATT 的 KE（梁扭转渐变方向）被忽略，整条线按 KB 方向定向。"));
    }
}

void ApdlInterpreter::cmdAatt(const QStringList& f) {
    const std::optional<int> mat = optInteger(f, 1), real = optInteger(f, 2), type = optInteger(f, 3), esys = optInteger(f, 4), sec = optInteger(f, 5);
    for (auto& [id, area] : areas_) {
        if (!area.sel) continue;
        if (mat) area.aatt.mat = *mat;
        if (real) area.aatt.real = *real;
        if (type) area.aatt.type = *type;
        if (esys) area.aatt.esys = *esys;
        if (sec) area.aatt.secnum = *sec;
    }
}

void ApdlInterpreter::cmdKatt(const QStringList& f) {
    const std::optional<int> mat = optInteger(f, 1), real = optInteger(f, 2), type = optInteger(f, 3), esys = optInteger(f, 4);
    for (auto& [id, kp] : kps_) {
        if (!kp.sel) continue;
        if (mat) kp.katt.mat = *mat;
        if (real) kp.katt.real = *real;
        if (type) kp.katt.type = *type;
        if (esys) kp.katt.esys = *esys;
    }
}

void ApdlInterpreter::cmdKmesh(const QStringList& f) {
    for (int kp : entityList(EntityKind::Keypoint, f, 1, 2, 3)) {
        const bool hadNode = kps_.at(kp).node > 0 && nodes_.count(kps_.at(kp).node) > 0;
        const int node = ensureKpNode(kp);
        const Attr attr = kps_.at(kp).katt.resolve(attr_);
        const auto et = ets_.find(attr.type);
        if (!hadNode && et != ets_.end() && elementFamily(et->second.name) == ElemFamily::Mass) {
            const int id = nextElemId();
            ElemRec rec;
            rec.attr = attr;
            rec.nodes = {node};
            elems_[id] = rec;
            lastElement_ = id;
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Attributes and properties

void ApdlInterpreter::cmdEt(const QStringList& f) {
    const int id = integer(f, 1);
    if (id <= 0) throw ApdlError(QStringLiteral("ET 的类型号无效"));
    const QString raw = label(f, 2);
    bool numeric = false;
    const int number = raw.toInt(&numeric);
    EtRec rec;
    rec.name = numeric ? elementNameForNumber(number) : raw;
    for (int k = 1; k <= 6; ++k) {
        rec.keyopt[static_cast<std::size_t>(k)] = integer(f, 2 + k, 0);
    }
    ets_[id] = rec;
}

void ApdlInterpreter::cmdMp(const QStringList& f) {
    const QString lab = label(f, 1);
    const int mat = integer(f, 2, 1);
    mats_[mat][lab] = number(f, 3);
    for (int i = 4; i <= 7; ++i) {
        if (!blank(f, i) && number(f, i) != 0.0) {
            note(QStringLiteral("mp-temperature"), QStringLiteral("MP 的温度多项式系数（C1–C4）被忽略，仅取常数项 C0。"));
            break;
        }
    }
}

void ApdlInterpreter::cmdMpdata(const QStringList& f) {
    // MPDATA,Lab,MAT,STLOC,C1..C6 or the CDWRITE form MPDATA,R5.0,LENGTH,Lab,MAT,STLOC,C1..
    const bool archived = field(f, 1).toUpper().startsWith(QLatin1Char('R')) && field(f, 1).size() > 1
                          && field(f, 1).at(1).isDigit();
    const int shift = archived ? 2 : 0;
    const QString lab = label(f, 1 + shift);
    const int mat = integer(f, 2 + shift, 1);
    const int stloc = integer(f, 3 + shift, 1);
    if (stloc == 1 && !blank(f, 4 + shift)) {
        mats_[mat][lab] = number(f, 4 + shift);
    } else if (!mats_[mat].contains(lab) && !blank(f, 4 + shift)) {
        mats_[mat][lab] = number(f, 4 + shift);
    }
    if (stloc > 1 || !blank(f, 5 + shift)) {
        note(QStringLiteral("mpdata-temperature"), QStringLiteral("温度相关材料表（MPTEMP/MPDATA）只取第一个温度点的数值。"));
    }
}

void ApdlInterpreter::cmdReal(const QStringList& f) {
    const QString name = f.value(0);
    if (name == QStringLiteral("RMORE")) {
        if (lastRealSet_ <= 0 || reals_.count(lastRealSet_) == 0) throw ApdlError(QStringLiteral("RMORE 之前没有 R 命令"));
        std::vector<double>& values = reals_[lastRealSet_];
        const std::size_t base = ((values.size() + 5) / 6) * 6;
        values.resize(base + 6, 0.0);
        for (int i = 1; i <= 6; ++i) values[base + static_cast<std::size_t>(i - 1)] = number(f, i, 0.0);
        return;
    }
    const int set = integer(f, 1);
    if (set <= 0) throw ApdlError(QStringLiteral("R 的实常数组号无效"));
    std::vector<double> values(6, 0.0);
    for (int i = 2; i <= 7; ++i) values[static_cast<std::size_t>(i - 2)] = number(f, i, 0.0);
    reals_[set] = values;
    lastRealSet_ = set;
}

void ApdlInterpreter::cmdSectype(const QStringList& f) {
    const int id = integer(f, 1);
    if (id <= 0) throw ApdlError(QStringLiteral("SECTYPE 的截面号无效"));
    SectionRec rec;
    rec.type = label(f, 2);
    rec.subtype = label(f, 3);
    rec.name = unquote(field(f, 4));
    sections_[id] = rec;
    currentSection_ = id;
}

void ApdlInterpreter::cmdSecdata(const QStringList& f) {
    const auto it = sections_.find(currentSection_);
    if (it == sections_.end()) throw ApdlError(QStringLiteral("SECDATA 之前没有 SECTYPE"));
    std::vector<double> values;
    for (int i = 1; i < f.size(); ++i) values.push_back(number(f, i, 0.0));
    while (!values.empty() && values.back() == 0.0) values.pop_back();
    if (it->second.type == QStringLiteral("SHELL")) {
        it->second.layers.push_back(values.empty() ? 0.0 : values.front());
    } else {
        it->second.data = values;
    }
}

int ApdlInterpreter::dofIndex(const QString& lab, bool force) {
    static const QStringList displacement = {QStringLiteral("UX"), QStringLiteral("UY"), QStringLiteral("UZ"),
                                             QStringLiteral("ROTX"), QStringLiteral("ROTY"), QStringLiteral("ROTZ")};
    static const QStringList forces = {QStringLiteral("FX"), QStringLiteral("FY"), QStringLiteral("FZ"),
                                       QStringLiteral("MX"), QStringLiteral("MY"), QStringLiteral("MZ")};
    return static_cast<int>((force ? forces : displacement).indexOf(lab));
}

void ApdlInterpreter::cmdDof(const QStringList& f, bool keypoint) {
    const std::vector<int> ids = keypoint ? entityList(EntityKind::Keypoint, f, 1, -1, -1, false)
                                          : entityList(EntityKind::Node, f, 1, 5, 6, false);
    QStringList labels = {label(f, 2)};
    for (int i = keypoint ? 6 : 7; i <= (keypoint ? 10 : 11); ++i) {
        if (!blank(f, i)) labels.push_back(label(f, i));
    }
    const double value = number(f, 3, 0.0);
    std::vector<int> dofs;
    for (const QString& lab : labels) {
        if (lab == QStringLiteral("ALL")) {
            for (int d = 0; d < 6; ++d) dofs.push_back(d);
        } else if (lab == QStringLiteral("SYMM") || lab == QStringLiteral("ASYM")) {
            throw ApdlError(QStringLiteral("对称/反对称约束 %1 不支持").arg(lab));
        } else {
            const int d = dofIndex(lab, false);
            if (d >= 0) {
                dofs.push_back(d);
            } else if (!lab.isEmpty()) {
                note(QStringLiteral("dof-") + lab, QStringLiteral("非结构自由度约束 %1 被忽略。").arg(lab));
            }
        }
    }
    auto& map = keypoint ? kpD_ : nodalD_;
    for (int id : ids) {
        for (int d : dofs) map[id][static_cast<std::size_t>(d)] = value;
    }
}

void ApdlInterpreter::cmdDofDelete(const QStringList& f, bool keypoint) {
    const std::vector<int> ids = keypoint ? entityList(EntityKind::Keypoint, f, 1)
                                          : entityList(EntityKind::Node, f, 1, 3, 4);
    const QString lab = label(f, 2);
    auto& map = keypoint ? kpD_ : nodalD_;
    for (int id : ids) {
        const auto it = map.find(id);
        if (it == map.end()) continue;
        if (lab.isEmpty() || lab == QStringLiteral("ALL")) {
            map.erase(it);
        } else if (const int d = dofIndex(lab, false); d >= 0) {
            it->second[static_cast<std::size_t>(d)].reset();
        }
    }
}

void ApdlInterpreter::cmdDl(const QStringList& f) {
    const std::vector<int> ids = entityList(EntityKind::Line, f, 1, -1, -1, false);
    const QString lab = label(f, 3);
    const double value = number(f, 4, 0.0);
    std::vector<int> dofs;
    if (lab == QStringLiteral("ALL")) {
        dofs = {0, 1, 2, 3, 4, 5};
    } else if (const int d = dofIndex(lab, false); d >= 0) {
        dofs = {d};
    } else {
        throw ApdlError(QStringLiteral("DL 约束 %1 不支持").arg(lab));
    }
    for (int id : ids) {
        for (int d : dofs) lineD_[id][static_cast<std::size_t>(d)] = value;
    }
}

void ApdlInterpreter::cmdForce(const QStringList& f, bool keypoint) {
    const std::vector<int> ids = keypoint ? entityList(EntityKind::Keypoint, f, 1, -1, -1, false)
                                          : entityList(EntityKind::Node, f, 1, 5, 6, false);
    const QString lab = label(f, 2);
    const int d = dofIndex(lab, true);
    if (d < 0) {
        throw ApdlError(QStringLiteral("荷载类型 %1 不支持").arg(lab));
    }
    const double value = number(f, 3, 0.0);
    if (!blank(f, 4) && number(f, 4) != 0.0) {
        note(QStringLiteral("force-imag"), QStringLiteral("F 命令的虚部（VALUE2，谐响应）被忽略。"));
    }
    auto& map = keypoint ? kpF_ : nodalF_;
    for (int id : ids) {
        std::optional<double>& slot = map[id][static_cast<std::size_t>(d)];
        if (forceCumulation_ == QStringLiteral("ADD")) {
            slot = slot.value_or(0.0) + value;
        } else if (forceCumulation_ == QStringLiteral("IGNO")) {
            if (!slot) slot = value;
        } else {
            slot = value;
        }
    }
}

void ApdlInterpreter::cmdForceDelete(const QStringList& f, bool keypoint) {
    const std::vector<int> ids = keypoint ? entityList(EntityKind::Keypoint, f, 1)
                                          : entityList(EntityKind::Node, f, 1, 3, 4);
    const QString lab = label(f, 2);
    auto& map = keypoint ? kpF_ : nodalF_;
    for (int id : ids) {
        const auto it = map.find(id);
        if (it == map.end()) continue;
        if (lab.isEmpty() || lab == QStringLiteral("ALL")) {
            map.erase(it);
        } else if (const int d = dofIndex(lab, true); d >= 0) {
            it->second[static_cast<std::size_t>(d)].reset();
        }
    }
}

void ApdlInterpreter::cmdInistate(const QStringList& f) {
    const QString action = label(f, 1);
    if (action == QStringLiteral("SET")) {
        const QString what = label(f, 2);
        if (what == QStringLiteral("CSYS")) {
            const QString value = label(f, 3);
            inistateCsys_ = value == QStringLiteral("ELEM") ? -2 : (value == QStringLiteral("MAT") ? -1 : integer(f, 3, -2));
        } else if (what == QStringLiteral("DTYP")) {
            const QString type = label(f, 3);
            if (type == QStringLiteral("STRE") || type.isEmpty()) {
                inistateStress_ = true;
                inistateTypeSupported_ = true;
            } else if (type == QStringLiteral("EPEL")) {
                inistateStress_ = false;
                inistateTypeSupported_ = true;
            } else {
                inistateTypeSupported_ = false;
                note(QStringLiteral("inistate-") + type, QStringLiteral("INISTATE 数据类型 %1 不支持，相应定义被忽略。").arg(type));
            }
        } else {
            note(QStringLiteral("inistate-set-") + what, QStringLiteral("INISTATE,SET,%1 不支持。").arg(what));
        }
        return;
    }
    if (action == QStringLiteral("DEFINE") || action == QStringLiteral("DEFI")) {
        const QString target = label(f, 2);
        const std::vector<int> ids = (target.isEmpty() || target == QStringLiteral("ALL"))
                                         ? selectedIds(EntityKind::Element)
                                         : entityList(EntityKind::Element, f, 2, -1, -1, false);
        if (!blank(f, 3) || !blank(f, 4) || !blank(f, 5)) {
            note(QStringLiteral("inistate-point"), QStringLiteral("INISTATE 按积分点/层/截面点定义的数据按整单元均匀值导入。"));
        }
        InitialStateRec state;
        state.stress = inistateStress_;
        bool resultsDependent = false;
        QString failure;
        for (int k = 0; k < 6; ++k) {
            try {
                state.c[static_cast<std::size_t>(k)] = number(f, 6 + k, 0.0);
            } catch (const ResultsDependentError&) {
                resultsDependent = true;
            } catch (const ApdlError& error) {
                failure = error.message();
            }
        }
        if (resultsDependent || !failure.isEmpty()) {
            for (int id : ids) {
                if (const auto it = inistateDeleted_.find(id); it != inistateDeleted_.end()) {
                    inistate_[id] = it->second;
                    inistateDeleted_.erase(it);
                }
                if (inistate_.count(id) > 0) inistateRedefineSkipped_.insert(id);
            }
            if (resultsDependent) {
                throw ResultsDependentError(QStringLiteral("INISTATE 数值依赖求解结果，保留此前的初始状态"));
            }
            throw ApdlError(QStringLiteral("%1，保留此前的初始状态").arg(failure));
        }
        if (!inistateTypeSupported_) {
            throw ApdlError(QStringLiteral("INISTATE 数据类型不支持"));
        }
        if (inistateCsys_ != -2 && inistateCsys_ != -1) {
            note(QStringLiteral("inistate-csys"), QStringLiteral("INISTATE 以整体坐标系给出的分量按单元坐标系解释。"));
        }
        for (int id : ids) {
            inistate_[id] = state;
            inistateDeleted_.erase(id);
            inistateRedefineSkipped_.erase(id);
        }
        return;
    }
    if (action == QStringLiteral("DELE") || action == QStringLiteral("DELETE")) {
        const std::vector<int> ids = blank(f, 2) || label(f, 2) == QStringLiteral("ALL")
                                         ? selectedIds(EntityKind::Element)
                                         : entityList(EntityKind::Element, f, 2, -1, -1, false);
        for (int id : ids) {
            if (const auto it = inistate_.find(id); it != inistate_.end()) {
                inistateDeleted_[id] = it->second;
                inistate_.erase(it);
            }
        }
        return;
    }
    if (action == QStringLiteral("LIST") || action == QStringLiteral("WRITE")) {
        return;
    }
    throw ApdlError(QStringLiteral("INISTATE,%1 不支持").arg(action));
}

void ApdlInterpreter::cmdComponent(const QStringList& f) {
    const QString name = label(f, 1);
    if (name.isEmpty()) throw ApdlError(QStringLiteral("CM 缺少组件名"));
    const std::optional<EntityKind> kind = entityKindFromLabel(label(f, 2));
    if (!kind) throw ApdlError(QStringLiteral("CM 的实体类型 %1 不支持").arg(label(f, 2)));
    components_[name] = Component{*kind, selectedIds(*kind)};
}

void ApdlInterpreter::cmdCmsel(const QStringList& f) {
    const QString type = label(f, 1).isEmpty() ? QStringLiteral("S") : label(f, 1);
    auto applyComponent = [&](const Component& component, const QString& selectType) {
        const std::set<int> members(component.ids.begin(), component.ids.end());
        auto pred = [&members](int id, const auto&) { return members.count(id) > 0; };
        switch (component.kind) {
        case EntityKind::Node: applySelection(nodes_, selectType, pred); break;
        case EntityKind::Element: applySelection(elems_, selectType, pred); break;
        case EntityKind::Keypoint: applySelection(kps_, selectType, pred); break;
        case EntityKind::Line: applySelection(lines_, selectType, pred); break;
        case EntityKind::Area: applySelection(areas_, selectType, pred); break;
        }
    };
    if (type == QStringLiteral("ALL") || type == QStringLiteral("NONE")) {
        for (const Component& component : components_) {
            applyComponent(component, type == QStringLiteral("ALL") ? QStringLiteral("A") : QStringLiteral("U"));
        }
        return;
    }
    const QString name = label(f, 2);
    const auto it = components_.constFind(name);
    if (it == components_.constEnd()) throw ApdlError(QStringLiteral("组件 %1 不存在").arg(name));
    applyComponent(it.value(), type);
}

void ApdlInterpreter::cmdNummrg(const QStringList& f) {
    const QString lab = label(f, 1);
    double tolerance = 1.0e-4;
    if (!blank(f, 2)) {
        try {
            tolerance = number(f, 2);
        } catch (const ApdlError&) {
            tolerance = 1.0e-4;
        }
        if (!(tolerance > 0.0)) tolerance = 1.0e-4;
    }
    if (label(f, 4) == QStringLiteral("SELE")) {
        throw ApdlError(QStringLiteral("NUMMRG,,,,SELE 不支持"));
    }
    if (label(f, 5) == QStringLiteral("HIGH")) {
        note(QStringLiteral("nummrg-high"), QStringLiteral("NUMMRG 的 HIGH 选项被忽略，合并时保留较小编号。"));
    }
    if (lab == QStringLiteral("NODE") || lab == QStringLiteral("ALL")) mergeNodes(tolerance);
    if (lab == QStringLiteral("ELEM") || lab == QStringLiteral("ALL")) mergeElements();
    if (lab == QStringLiteral("KP") || lab == QStringLiteral("ALL")) mergeKeypoints(tolerance);
}

// CP,NSET,Lab,NODE1,...: only couplings of displacement DOFs are kept; coincident nodes coupled in
// all translations are merged when the model is built (see mergeCoupledNodes).
void ApdlInterpreter::cmdCouple(const QStringList& f) {
    const QString lab = label(f, 2);
    std::vector<int> dofs;
    if (lab == QStringLiteral("ALL")) {
        dofs = {0, 1, 2, 3, 4, 5};
    } else if (const int d = dofIndex(lab, false); d >= 0) {
        dofs = {d};
    } else {
        unsupported(QStringLiteral("CP"), QStringLiteral("自由度 %1 的耦合").arg(lab));
        return;
    }
    std::vector<int> nodes;
    for (int i = 3; i < f.size(); ++i) {
        if (blank(f, i)) continue;
        const int node = integer(f, i);
        if (node > 0) nodes.push_back(node);
    }
    for (std::size_t k = 1; k < nodes.size(); ++k) {
        auto& entry = couplings_[std::minmax(nodes.front(), nodes[k])];
        for (int d : dofs) entry[static_cast<std::size_t>(d)] = true;
    }
}

// CE,NEQN,CONST,NODE1,Lab1,C1,NODE2,Lab2,C2,...: a two-term equation C(u_a - u_b) = CONST on the same
// DOF counts as a coupling; a nonzero constant (e.g. a locked-in beam end rotation) is not imported.
void ApdlInterpreter::cmdConstraintEquation(const QStringList& f) {
    const bool twoTerms = !blank(f, 3) && !blank(f, 6) && blank(f, 9);
    const QString lab1 = label(f, 4);
    const QString lab2 = label(f, 7);
    const int d = dofIndex(lab1, false);
    const double c1 = number(f, 5, 1.0);
    const double c2 = number(f, 8, 1.0);
    if (!twoTerms || lab1 != lab2 || d < 0 || c1 == 0.0 || std::abs(c1 + c2) > 1.0e-12 * std::abs(c1)) {
        unsupported(QStringLiteral("CE"), QStringLiteral("多项或非对称约束方程"));
        return;
    }
    couplings_[std::minmax(integer(f, 3), integer(f, 6))][static_cast<std::size_t>(d)] = true;
    if (number(f, 2, 0.0) != 0.0) ++couplingOffsets_;
}

void ApdlInterpreter::mergeCoupledNodes() {
    std::set<int> rotational;
    for (const auto& [id, e] : elems_) {
        const auto et = ets_.find(e.attr.type);
        if (et != ets_.end() && elementFamily(et->second.name) == ElemFamily::Beam) {
            rotational.insert(e.nodes.begin(), e.nodes.end());
        }
    }
    std::map<int, int> parent;
    std::function<int(int)> root = [&](int n) {
        auto it = parent.find(n);
        if (it == parent.end() || it->second == n) return n;
        return it->second = root(it->second);
    };
    for (const auto& [pair, dofs] : couplings_) {
        const auto a = nodes_.find(pair.first);
        const auto b = nodes_.find(pair.second);
        if (a == nodes_.end() || b == nodes_.end() || pair.first == pair.second) continue;
        if (!(dofs[0] && dofs[1] && dofs[2])) continue;
        // A hinge (translations only) between two beam ends stays two nodes.
        const bool rotationsTied = dofs[3] && dofs[4] && dofs[5];
        if (!rotationsTied && rotational.count(pair.first) > 0 && rotational.count(pair.second) > 0) continue;
        const double scale = std::max(1.0, std::max(a->second.x.norm(), b->second.x.norm()));
        if ((a->second.x - b->second.x).norm() > 1.0e-9 * scale) continue;
        const int ra = root(pair.first), rb = root(pair.second);
        if (ra != rb) parent[std::max(ra, rb)] = std::min(ra, rb);
    }
    std::unordered_map<int, int> mapping;
    for (const auto& [node, unused] : parent) {
        (void)unused;
        const int target = root(node);
        if (target != node) mapping[node] = target;
    }
    coupledNodeMerges_ = static_cast<int>(mapping.size());
    remapNodes(mapping, true);
}

void ApdlInterpreter::cmdUnits(const QStringList& f) {
    const QString lab = label(f, 1);
    UnitScale u;
    u.declared = true;
    u.label = lab;
    if (lab == QStringLiteral("SI") || lab == QStringLiteral("MKS")) {
        u.length = 1.0; u.mass = 1.0; u.force = 1.0;
    } else if (lab == QStringLiteral("MPA")) {
        u.length = 1.0e-3; u.mass = 1.0e3; u.force = 1.0;
    } else if (lab == QStringLiteral("CGS")) {
        u.length = 1.0e-2; u.mass = 1.0e-3; u.force = 1.0e-5;
    } else if (lab == QStringLiteral("UMKS")) {
        u.length = 1.0e-6; u.mass = 1.0; u.force = 1.0e-6;
    } else if (lab == QStringLiteral("BFT")) {
        u.length = 0.3048; u.mass = 14.5939029; u.force = 4.4482216152605;
    } else if (lab == QStringLiteral("BIN")) {
        u.length = 0.0254; u.mass = 4.4482216152605 / 0.0254; u.force = 4.4482216152605;
    } else if (lab == QStringLiteral("USER")) {
        u.length = number(f, 2, 1.0);
        u.mass = number(f, 3, 1.0);
        const double time = number(f, 4, 1.0);
        u.force = u.mass * u.length / (time * time);
    } else {
        throw ApdlError(QStringLiteral("/UNITS,%1 不支持").arg(lab));
    }
    units_ = u;
}

// ---------------------------------------------------------------------------------------------
// CDWRITE blocks

namespace {
bool looksLikeCommandLine(const QString& text) {
    if (text.isEmpty()) return false;
    const QChar c = text.at(0);
    return c.isLetter() || c == QLatin1Char('/') || c == QLatin1Char('*') || c == QLatin1Char(':');
}

bool isBlockTerminator(const QString& text) {
    const QString t = text.trimmed().toUpper();
    return t == QStringLiteral("-1") || t.startsWith(QStringLiteral("-1 ")) || t.startsWith(QStringLiteral("N,R5"))
           || t.startsWith(QStringLiteral("-1,"));
}
} // namespace

void ApdlInterpreter::cmdNblock(Program& program, int index, int* next, const QStringList& f) {
    (void)f;
    const int count = static_cast<int>(program.statements.size());
    if (index + 1 >= count) throw ApdlError(QStringLiteral("NBLOCK 缺少格式行"));
    const std::vector<FortranItem> items = FortranFormatParser(program.statements[static_cast<std::size_t>(index + 1)].text).parse();
    int leadingIntegers = 0;
    for (const FortranItem& item : items) {
        if (item.kind == FortranItem::Kind::Integer) ++leadingIntegers;
        else if (item.kind == FortranItem::Kind::Real) break;
    }
    int i = index + 2;
    for (; i < count; ++i) {
        const Statement& st = program.statements[static_cast<std::size_t>(i)];
        if (isBlockTerminator(st.text)) { ++i; break; }
        if (looksLikeCommandLine(st.text)) break;
        const std::vector<std::optional<double>> v = readFortranRecord(st.raw, items);
        if (v.empty() || !v[0]) continue;
        const int id = nearestInt(*v[0]);
        auto coordinate = [&](int k) {
            const std::size_t at = static_cast<std::size_t>(leadingIntegers + k);
            return at < v.size() && v[at] ? *v[at] : 0.0;
        };
        nodes_[id] = NodeRec{Vec3(coordinate(0), coordinate(1), coordinate(2)), true};
    }
    *next = i;
}

void ApdlInterpreter::cmdEblock(Program& program, int index, int* next, const QStringList& f) {
    const bool solid = label(f, 2) == QStringLiteral("SOLID");
    const int count = static_cast<int>(program.statements.size());
    if (index + 1 >= count) throw ApdlError(QStringLiteral("EBLOCK 缺少格式行"));
    const std::vector<FortranItem> items = FortranFormatParser(program.statements[static_cast<std::size_t>(index + 1)].text).parse();
    int i = index + 2;
    auto valueAt = [](const std::vector<std::optional<double>>& v, std::size_t k) {
        return k < v.size() && v[k] ? nearestInt(*v[k]) : 0;
    };
    for (; i < count; ++i) {
        const Statement& st = program.statements[static_cast<std::size_t>(i)];
        if (isBlockTerminator(st.text)) { ++i; break; }
        if (looksLikeCommandLine(st.text)) break;
        const std::vector<std::optional<double>> v = readFortranRecord(st.raw, items);
        if (v.empty()) continue;
        ElemRec rec;
        int id = 0;
        if (solid) {
            rec.attr.mat = valueAt(v, 0);
            rec.attr.type = valueAt(v, 1);
            rec.attr.real = valueAt(v, 2);
            rec.attr.secnum = valueAt(v, 3);
            rec.attr.esys = valueAt(v, 4);
            const int nodeCount = valueAt(v, 8);
            id = valueAt(v, 10);
            for (int k = 0; k < std::min(nodeCount, 8); ++k) rec.nodes.push_back(valueAt(v, static_cast<std::size_t>(11 + k)));
            while (static_cast<int>(rec.nodes.size()) < nodeCount && i + 1 < count) {
                ++i;
                const std::vector<std::optional<double>> more = readFortranRecord(program.statements[static_cast<std::size_t>(i)].raw, items);
                for (std::size_t k = 0; k < more.size() && static_cast<int>(rec.nodes.size()) < nodeCount; ++k) {
                    rec.nodes.push_back(valueAt(more, k));
                }
            }
        } else {
            id = valueAt(v, 0);
            rec.attr.type = valueAt(v, 1);
            rec.attr.real = valueAt(v, 2);
            rec.attr.mat = valueAt(v, 3);
            rec.attr.secnum = valueAt(v, 4);
            for (std::size_t k = 5; k < v.size(); ++k) {
                if (valueAt(v, k) > 0) rec.nodes.push_back(valueAt(v, k));
            }
            note(QStringLiteral("eblock-nonsolid"), QStringLiteral("非 SOLID 格式的 EBLOCK（通常为接触/表面单元）按 编号/类型/实常数/材料/截面/节点 顺序读取。"));
        }
        if (id <= 0) continue;
        elems_[id] = rec;
        lastElement_ = id;
    }
    *next = i;
}

void ApdlInterpreter::cmdRlblock(Program& program, int index, int* next, const QStringList& f) {
    const int count = static_cast<int>(program.statements.size());
    if (index + 2 >= count) throw ApdlError(QStringLiteral("RLBLOCK 缺少格式行"));
    const std::vector<FortranItem> first = FortranFormatParser(program.statements[static_cast<std::size_t>(index + 1)].text).parse();
    const std::vector<FortranItem> rest = FortranFormatParser(program.statements[static_cast<std::size_t>(index + 2)].text).parse();
    const int sets = integer(f, 1, 0);
    int i = index + 3;
    for (int s = 0; s < sets && i < count; ++s) {
        if (looksLikeCommandLine(program.statements[static_cast<std::size_t>(i)].text)) break;
        const std::vector<std::optional<double>> head = readFortranRecord(program.statements[static_cast<std::size_t>(i)].raw, first);
        ++i;
        if (head.size() < 2 || !head[0]) continue;
        const int set = nearestInt(*head[0]);
        const int valueCount = head[1] ? nearestInt(*head[1]) : 0;
        std::vector<double> values;
        for (std::size_t k = 2; k < head.size() && static_cast<int>(values.size()) < valueCount; ++k) values.push_back(head[k].value_or(0.0));
        while (static_cast<int>(values.size()) < valueCount && i < count
               && !looksLikeCommandLine(program.statements[static_cast<std::size_t>(i)].text)) {
            const std::vector<std::optional<double>> more = readFortranRecord(program.statements[static_cast<std::size_t>(i)].raw, rest);
            ++i;
            for (std::size_t k = 0; k < more.size() && static_cast<int>(values.size()) < valueCount; ++k) values.push_back(more[k].value_or(0.0));
        }
        reals_[set] = values;
    }
    *next = i;
}

void ApdlInterpreter::cmdCmblock(Program& program, int index, int* next, const QStringList& f) {
    const QString name = label(f, 1);
    const std::optional<EntityKind> kind = entityKindFromLabel(label(f, 2));
    const int total = integer(f, 3, 0);
    const int count = static_cast<int>(program.statements.size());
    if (index + 1 >= count) throw ApdlError(QStringLiteral("CMBLOCK 缺少格式行"));
    const std::vector<FortranItem> items = FortranFormatParser(program.statements[static_cast<std::size_t>(index + 1)].text).parse();
    std::vector<int> raw;
    int i = index + 2;
    while (static_cast<int>(raw.size()) < total && i < count && !looksLikeCommandLine(program.statements[static_cast<std::size_t>(i)].text)) {
        for (const std::optional<double>& v : readFortranRecord(program.statements[static_cast<std::size_t>(i)].raw, items)) {
            if (v && static_cast<int>(raw.size()) < total) raw.push_back(nearestInt(*v));
        }
        ++i;
    }
    *next = i;
    if (!kind) {
        note(QStringLiteral("cmblock-") + label(f, 2), QStringLiteral("CMBLOCK 中的 %1 组件被忽略。").arg(label(f, 2)));
        return;
    }
    Component component{*kind, {}};
    for (std::size_t k = 0; k < raw.size(); ++k) {
        if (raw[k] < 0 && !component.ids.empty()) {
            for (int id = component.ids.back() + 1; id <= -raw[k]; ++id) component.ids.push_back(id);
        } else if (raw[k] > 0) {
            component.ids.push_back(raw[k]);
        }
    }
    components_[name] = component;
}

void ApdlInterpreter::cmdEtblock(Program& program, int index, int* next, const QStringList& f) {
    (void)f;
    const int count = static_cast<int>(program.statements.size());
    if (index + 1 >= count) throw ApdlError(QStringLiteral("ETBLOCK 缺少格式行"));
    const std::vector<FortranItem> items = FortranFormatParser(program.statements[static_cast<std::size_t>(index + 1)].text).parse();
    int i = index + 2;
    for (; i < count; ++i) {
        const Statement& st = program.statements[static_cast<std::size_t>(i)];
        if (isBlockTerminator(st.text)) { ++i; break; }
        if (looksLikeCommandLine(st.text)) break;
        const std::vector<std::optional<double>> v = readFortranRecord(st.raw, items);
        if (v.size() < 2 || !v[0] || !v[1]) continue;
        EtRec rec;
        rec.name = elementNameForNumber(nearestInt(*v[1]));
        for (std::size_t k = 2; k < v.size() && k - 1 < rec.keyopt.size(); ++k) rec.keyopt[k - 1] = v[k] ? nearestInt(*v[k]) : 0;
        ets_[nearestInt(*v[0])] = rec;
    }
    *next = i;
}

void ApdlInterpreter::skipDataBlock(Program& program, int index, int* next) {
    const int count = static_cast<int>(program.statements.size());
    int i = index + 1;
    while (i < count) {
        const QString& text = program.statements[static_cast<std::size_t>(i)].text;
        if (isBlockTerminator(text)) { ++i; break; }
        if (looksLikeCommandLine(text)) break;
        ++i;
    }
    *next = i;
}

void ApdlInterpreter::snapshotLoads(const QString& reason) {
    LoadSnapshot snapshot;
    snapshot.step = static_cast<int>(snapshots_.size()) + 1;
    snapshot.analysis = analysisLabel(antype_) + reason;
    snapshot.nodal = nodalF_;
    snapshot.keypoint = kpF_;
    snapshots_.push_back(std::move(snapshot));
}

void ApdlInterpreter::unsupported(const QString& name, const QString& detail) {
    auto& entry = unsupported_[name];
    if (entry.first == 0) {
        entry.second = here() + (detail.isEmpty() ? QString() : QStringLiteral("，") + detail);
    }
    ++entry.first;
}

// ---------------------------------------------------------------------------------------------
// Command dispatch

namespace {
const QStringList& knownCommands() {
    static const QStringList commands = {
        // control and parameters
        QStringLiteral("*DO"), QStringLiteral("*DOWHILE"), QStringLiteral("*ENDDO"), QStringLiteral("*IF"),
        QStringLiteral("*ELSEIF"), QStringLiteral("*ELSE"), QStringLiteral("*ENDIF"), QStringLiteral("*CYCLE"),
        QStringLiteral("*EXIT"), QStringLiteral("*GO"), QStringLiteral("*CREATE"), QStringLiteral("*END"),
        QStringLiteral("*USE"), QStringLiteral("*RETURN"), QStringLiteral("*SET"), QStringLiteral("*DEL"),
        QStringLiteral("*DIM"), QStringLiteral("*GET"), QStringLiteral("*VGET"), QStringLiteral("*VFILL"),
        QStringLiteral("*VREAD"), QStringLiteral("*VWRITE"), QStringLiteral("*MWRITE"), QStringLiteral("*MSG"),
        QStringLiteral("*AFUN"), QStringLiteral("*REPEAT"), QStringLiteral("*STATUS"), QStringLiteral("*LIST"),
        QStringLiteral("*CFOPEN"), QStringLiteral("*CFWRITE"), QStringLiteral("*CFCLOS"), QStringLiteral("*ASK"),
        QStringLiteral("*ULIB"), QStringLiteral("*ABBR"), QStringLiteral("*VLEN"), QStringLiteral("*VMASK"),
        QStringLiteral("*VOPER"), QStringLiteral("*VFUN"), QStringLiteral("*VSCFUN"), QStringLiteral("*MOPER"),
        // processors and files
        QStringLiteral("/PREP7"), QStringLiteral("/SOLU"), QStringLiteral("/POST1"), QStringLiteral("/POST26"),
        QStringLiteral("/AUX2"), QStringLiteral("/AUX3"), QStringLiteral("/AUX12"), QStringLiteral("/AUX15"),
        QStringLiteral("FINISH"), QStringLiteral("/CLEAR"), QStringLiteral("/EOF"), QStringLiteral("/INPUT"),
        QStringLiteral("CDREAD"), QStringLiteral("/UNITS"), QStringLiteral("RESUME"), QStringLiteral("SOLVE"),
        QStringLiteral("LSWRITE"), QStringLiteral("LSSOLVE"), QStringLiteral("ANTYPE"), QStringLiteral("UPCOORD"),
        // geometry and mesh
        QStringLiteral("N"), QStringLiteral("NGEN"), QStringLiteral("FILL"), QStringLiteral("NDELE"),
        QStringLiteral("NMODIF"), QStringLiteral("E"), QStringLiteral("EN"), QStringLiteral("EMORE"),
        QStringLiteral("EGEN"), QStringLiteral("EDELE"), QStringLiteral("EMODIF"), QStringLiteral("K"),
        QStringLiteral("KGEN"), QStringLiteral("KFILL"), QStringLiteral("KDELE"), QStringLiteral("KMODIF"),
        QStringLiteral("L"), QStringLiteral("LSTR"), QStringLiteral("LDIV"), QStringLiteral("LDELE"),
        QStringLiteral("A"), QStringLiteral("AL"), QStringLiteral("ADELE"), QStringLiteral("LESIZE"),
        QStringLiteral("ESIZE"), QStringLiteral("DESIZE"), QStringLiteral("SMRTSIZE"), QStringLiteral("LATT"),
        QStringLiteral("AATT"), QStringLiteral("KATT"), QStringLiteral("LMESH"), QStringLiteral("AMESH"),
        QStringLiteral("KMESH"), QStringLiteral("MSHAPE"), QStringLiteral("MSHKEY"), QStringLiteral("NUMMRG"),
        QStringLiteral("NUMCMP"), QStringLiteral("NUMSTR"), QStringLiteral("NUMOFF"), QStringLiteral("CSYS"),
        QStringLiteral("LOCAL"), QStringLiteral("CS"), QStringLiteral("CSKP"), QStringLiteral("CSDELE"),
        QStringLiteral("NBLOCK"), QStringLiteral("EBLOCK"), QStringLiteral("RLBLOCK"), QStringLiteral("CMBLOCK"),
        QStringLiteral("ETBLOCK"), QStringLiteral("SECBLOCK"),
        // attributes
        QStringLiteral("ET"), QStringLiteral("KEYOPT"), QStringLiteral("TYPE"), QStringLiteral("MAT"),
        QStringLiteral("REAL"), QStringLiteral("ESYS"), QStringLiteral("SECNUM"), QStringLiteral("MP"),
        QStringLiteral("MPDATA"), QStringLiteral("MPTEMP"), QStringLiteral("MPDELE"), QStringLiteral("TB"),
        QStringLiteral("TBDATA"), QStringLiteral("TBTEMP"), QStringLiteral("TBPT"), QStringLiteral("R"),
        QStringLiteral("RMORE"), QStringLiteral("SECTYPE"), QStringLiteral("SECDATA"), QStringLiteral("SECCONTROL"),
        QStringLiteral("SECOFFSET"),
        // selection
        QStringLiteral("NSEL"), QStringLiteral("ESEL"), QStringLiteral("KSEL"), QStringLiteral("LSEL"),
        QStringLiteral("ASEL"), QStringLiteral("ALLSEL"), QStringLiteral("NSLE"), QStringLiteral("ESLN"),
        QStringLiteral("NSLK"), QStringLiteral("KSLN"), QStringLiteral("NSLL"), QStringLiteral("ESLL"),
        QStringLiteral("KSLL"), QStringLiteral("LSLK"), QStringLiteral("LSLA"), QStringLiteral("ASLL"),
        QStringLiteral("ESLA"), QStringLiteral("NSLA"), QStringLiteral("CM"), QStringLiteral("CMSEL"),
        QStringLiteral("CMDELE"), QStringLiteral("SELTOL"),
        // loads
        QStringLiteral("D"), QStringLiteral("DDELE"), QStringLiteral("DK"), QStringLiteral("DKDELE"),
        QStringLiteral("DL"), QStringLiteral("F"), QStringLiteral("FDELE"), QStringLiteral("FK"),
        QStringLiteral("FKDELE"), QStringLiteral("FCUM"), QStringLiteral("ACEL"), QStringLiteral("TREF"),
        QStringLiteral("TUNIF"), QStringLiteral("BFUNIF"), QStringLiteral("INISTATE"),
    };
    return commands;
}

const QSet<QString>& silentCommands() {
    static const QSet<QString> commands = {
        QStringLiteral("/TITLE"), QStringLiteral("/STITLE"), QStringLiteral("/COM"), QStringLiteral("/NOPR"),
        QStringLiteral("/GOPR"), QStringLiteral("/GO"), QStringLiteral("/PNUM"), QStringLiteral("/NUMBER"),
        QStringLiteral("/VIEW"), QStringLiteral("/ANGLE"), QStringLiteral("/AUTO"), QStringLiteral("/REPLOT"),
        QStringLiteral("/ESHAPE"), QStringLiteral("/PSYMB"), QStringLiteral("/TRIAD"), QStringLiteral("/UIS"),
        QStringLiteral("/SHOW"), QStringLiteral("/DEVICE"), QStringLiteral("/GRAPHICS"), QStringLiteral("/PLOPTS"),
        QStringLiteral("/FILNAME"), QStringLiteral("/JOBNAME"), QStringLiteral("/CWD"), QStringLiteral("/OUTPUT"),
        QStringLiteral("/CONFIG"), QStringLiteral("/BATCH"), QStringLiteral("/MENU"), QStringLiteral("/PSF"),
        QStringLiteral("/PBC"), QStringLiteral("/DSCALE"), QStringLiteral("/CONTOUR"), QStringLiteral("/RGB"),
        QStringLiteral("/COLOR"), QStringLiteral("/ERASE"), QStringLiteral("/NOERASE"), QStringLiteral("/WINDOW"),
        QStringLiteral("/TYPE"), QStringLiteral("/EDGE"), QStringLiteral("/GLINE"), QStringLiteral("/DIST"),
        QStringLiteral("/FOCUS"), QStringLiteral("/ZOOM"), QStringLiteral("/USER"), QStringLiteral("/VUP"),
        QStringLiteral("/VCONE"), QStringLiteral("/XRANGE"), QStringLiteral("/YRANGE"), QStringLiteral("/AXLAB"),
        QStringLiteral("/GROPT"), QStringLiteral("/GTHK"), QStringLiteral("/GRID"), QStringLiteral("/HEADER"),
        QStringLiteral("/PAGE"), QStringLiteral("/FORMAT"), QStringLiteral("/GFORMAT"), QStringLiteral("/SYS"),
        QStringLiteral("/DELETE"), QStringLiteral("/COPY"), QStringLiteral("/RENAME"), QStringLiteral("/MKDIR"),
        QStringLiteral("/RMDIR"), QStringLiteral("/PMACRO"), QStringLiteral("/PSEARCH"), QStringLiteral("/UCMD"),
        QStringLiteral("/MSTART"), QStringLiteral("/UDOC"), QStringLiteral("/CVAL"), QStringLiteral("/DV3D"),
        QStringLiteral("/HBC"), QStringLiteral("/CPLANE"), QStringLiteral("/VSCALE"), QStringLiteral("/LIGHT"),
        QStringLiteral("/SHADE"), QStringLiteral("/TRLCY"), QStringLiteral("/TXTRE"), QStringLiteral("/STATUS"),
        QStringLiteral("/PSTATUS"), QStringLiteral("/PMETH"), QStringLiteral("/GST"), QStringLiteral("/NERR"),
        QStringLiteral("/MSTART"), QStringLiteral("/WAIT"), QStringLiteral("/INQUIRE"), QStringLiteral("/LSPEC"),
        QStringLiteral("EPLOT"), QStringLiteral("NPLOT"), QStringLiteral("KPLOT"), QStringLiteral("LPLOT"),
        QStringLiteral("APLOT"), QStringLiteral("VPLOT"), QStringLiteral("GPLOT"), QStringLiteral("ELIST"),
        QStringLiteral("NLIST"), QStringLiteral("KLIST"), QStringLiteral("LLIST"), QStringLiteral("ALIST"),
        QStringLiteral("VLIST"), QStringLiteral("ETLIST"), QStringLiteral("MPLIST"), QStringLiteral("RLIST"),
        QStringLiteral("SLIST"), QStringLiteral("DLIST"), QStringLiteral("FLIST"), QStringLiteral("CMLIST"),
        QStringLiteral("SFELIST"), QStringLiteral("STAT"), QStringLiteral("CHECK"), QStringLiteral("SAVE"),
        QStringLiteral("PARSAV"), QStringLiteral("KEYW"), QStringLiteral("SHPP"), QStringLiteral("CDWRITE"),
        QStringLiteral("MOPT"), QStringLiteral("MSHMID"), QStringLiteral("NROTAT"), QStringLiteral("ETDELE"),
        QStringLiteral("RDELE"), QStringLiteral("SECDELE"), QStringLiteral("WPSTYLE"), QStringLiteral("TOLER"),
        QStringLiteral("EXPAND"), QStringLiteral("TIME"),
    };
    return commands;
}

const QSet<QString>& unsupportedLoadCommands() {
    static const QSet<QString> commands = {
        QStringLiteral("SFE"), QStringLiteral("SF"), QStringLiteral("SFA"), QStringLiteral("SFL"),
        QStringLiteral("SFBEAM"), QStringLiteral("SFGRAD"), QStringLiteral("BF"), QStringLiteral("BFE"),
        QStringLiteral("BFK"), QStringLiteral("BFL"), QStringLiteral("BFA"),
        QStringLiteral("CERIG"), QStringLiteral("RBE3"), QStringLiteral("CPINTF"),
        QStringLiteral("CEINTF"), QStringLiteral("DA"), QStringLiteral("OMEGA"), QStringLiteral("CMOMEGA"),
        QStringLiteral("DOMEGA"), QStringLiteral("CGLOC"), QStringLiteral("CGOMGA"),
    };
    return commands;
}
} // namespace

QString ApdlInterpreter::canonicalCommand(const QString& name) const {
    static const QSet<QString> known(knownCommands().begin(), knownCommands().end());
    if (known.contains(name) || silentCommands().contains(name) || unsupportedLoadCommands().contains(name)) {
        return name;
    }
    if (name.size() >= 4 && !name.startsWith(QLatin1Char('*'))) {
        QString match;
        auto consider = [&](const QString& candidate) {
            if (!candidate.startsWith(name)) return true;
            if (!match.isEmpty() && match != candidate) return false;
            match = candidate;
            return true;
        };
        for (const QString& candidate : knownCommands()) {
            if (!consider(candidate)) return name;
        }
        for (const QString& candidate : silentCommands()) {
            if (!consider(candidate)) return name;
        }
        if (!match.isEmpty()) return match;
    }
    return name;
}

Flow ApdlInterpreter::execute(Program& program, int index, int* next) {
    const Statement& st = program.statements[static_cast<std::size_t>(index)];
    QString text = st.text;
    if (text.startsWith(QLatin1Char(':'))) {
        return Flow::Normal;
    }
    if (text.contains(QLatin1Char('%'))) {
        text = substitutePercent(text);
    }
    if (!text.startsWith(QLatin1Char('*')) && !text.startsWith(QLatin1Char('/')) && tryAssignment(text)) {
        return Flow::Normal;
    }
    QStringList fields = splitTopLevel(text, QLatin1Char(','));
    for (QString& value : fields) {
        value = value.trimmed();
    }
    const qsizetype space = fields[0].indexOf(QRegularExpression(QStringLiteral("\\s")));
    if (space > 0) {
        const QString rest = fields[0].mid(space).trimmed();
        fields[0] = fields[0].left(space);
        fields.insert(1, rest);
    }
    fields[0] = canonicalCommand(fields[0].toUpper());
    return dispatch(program, index, next, fields);
}

Flow ApdlInterpreter::dispatch(Program& program, int index, int* next, const QStringList& f) {
    const QString& name = f[0];
    const int count = static_cast<int>(program.statements.size());

    // ---- control flow
    if (name == QStringLiteral("*DO")) {
        *next = program.blockEnd.at(index) + 1;
        return doLoop(program, index, f);
    }
    if (name == QStringLiteral("*DOWHILE")) {
        *next = program.blockEnd.at(index) + 1;
        return doWhile(program, index, f);
    }
    if (name == QStringLiteral("*IF")) {
        if (const auto it = program.ifBranches.find(index); it != program.ifBranches.end()) {
            *next = it->second.back() + 1;
            return ifBlock(program, index);
        }
        return singleLineIf(f);
    }
    if (name == QStringLiteral("*ELSEIF") || name == QStringLiteral("*ELSE") || name == QStringLiteral("*ENDIF")
        || name == QStringLiteral("*ENDDO") || name == QStringLiteral("*END")) {
        return Flow::Normal;
    }
    if (name == QStringLiteral("*CYCLE")) return Flow::Cycle;
    if (name == QStringLiteral("*EXIT")) return Flow::Exit;
    if (name == QStringLiteral("*GO")) {
        const QString target = label(f, 1);
        if (target == QStringLiteral("STOP")) return Flow::Stop;
        pendingGoto_ = target.startsWith(QLatin1Char(':')) ? target.mid(1) : target;
        return Flow::Goto;
    }
    if (name == QStringLiteral("*RETURN") || name == QStringLiteral("/EOF")) return Flow::EndFile;
    if (name == QStringLiteral("*CREATE")) {
        const int end = program.blockEnd.at(index);
        *next = end + 1;
        std::vector<Statement> body(program.statements.begin() + index + 1, program.statements.begin() + end);
        const QString macroName = unquote(field(f, 1)).section(QRegularExpression(QStringLiteral("[\\\\/]")), -1).toUpper();
        macros_.insert(macroName, buildProgram(std::move(body), macroName));
        missingMacros_.remove(macroName);
        return Flow::Normal;
    }
    if (name == QStringLiteral("*USE")) {
        return callMacro(unquote(field(f, 1)).section(QRegularExpression(QStringLiteral("[\\\\/]")), -1), f, 2);
    }
    if (name == QStringLiteral("/INPUT") || name == QStringLiteral("CDREAD")) {
        const bool cd = name == QStringLiteral("CDREAD");
        const QString path = resolveFile(field(f, cd ? 2 : 1), field(f, cd ? 3 : 2), cd ? QString() : field(f, 3));
        if (path.isEmpty()) {
            throw FatalApdlError(QStringLiteral("%1：%2 找不到输入文件 %3（请把它放在命令流同一文件夹）")
                                     .arg(here(), name, unquote(field(f, cd ? 2 : 1))));
        }
        if (!cd && !blank(f, 4)) {
            note(QStringLiteral("input-line"), QStringLiteral("/INPUT 的起始行/标签参数被忽略，整文件读入。"));
        }
        return runFile(path, true);
    }

    // ---- parameters
    if (name == QStringLiteral("*SET")) {
        static const QRegularExpression re(QStringLiteral("^([A-Za-z_][A-Za-z0-9_]*)\\s*(?:\\((.*)\\))?$"));
        const QRegularExpressionMatch match = re.match(field(f, 1));
        if (!match.hasMatch()) throw ApdlError(QStringLiteral("*SET 参数名无效"));
        assignValues(match.captured(1), match.captured(2), f.mid(2));
        return Flow::Normal;
    }
    if (name == QStringLiteral("*DEL")) {
        const QString target = label(f, 1);
        if (target == QStringLiteral("ALL") || target == QStringLiteral("_PRM")) params_.clear();
        else params_.remove(target);
        return Flow::Normal;
    }
    if (name == QStringLiteral("*DIM")) { cmdDim(f); return Flow::Normal; }
    if (name == QStringLiteral("*GET")) { cmdGet(f); return Flow::Normal; }
    if (name == QStringLiteral("*VGET")) { cmdVget(f); return Flow::Normal; }
    if (name == QStringLiteral("*VFILL")) { cmdVfill(f); return Flow::Normal; }
    if (name == QStringLiteral("*VREAD")) {
        *next = index + 2;
        cmdVread(program, index, f);
        return Flow::Normal;
    }
    if (name == QStringLiteral("*VWRITE") || name == QStringLiteral("*MWRITE")) {
        *next = std::min(count, index + 2);
        return Flow::Normal;
    }
    if (name == QStringLiteral("*MSG")) {
        int line = index + 1;
        while (line < count && program.statements[static_cast<std::size_t>(line)].text.endsWith(QLatin1Char('&'))) ++line;
        *next = std::min(count, line + 1);
        return Flow::Normal;
    }
    if (name == QStringLiteral("*AFUN")) {
        const QString mode = label(f, 1);
        if (mode == QStringLiteral("DEG")) degreesMode_ = true;
        else if (mode == QStringLiteral("RAD")) degreesMode_ = false;
        return Flow::Normal;
    }
    if (name == QStringLiteral("*REPEAT")) {
        if (lastRepeatFields_.isEmpty()) throw ApdlError(QStringLiteral("*REPEAT 之前没有可重复的命令"));
        const int total = integer(f, 1, 1);
        const QStringList base = lastRepeatFields_;
        for (int k = 1; k < total; ++k) {
            QStringList repeated = base;
            for (int j = 1; j <= 11 && j < repeated.size(); ++j) {
                const double inc = number(f, j + 1, 0.0);
                if (inc != 0.0 && !repeated[j].trimmed().isEmpty()) {
                    repeated[j] = formatNumber(evalNumber(base[j]) + k * inc);
                }
            }
            int ignored = 0;
            dispatch(program, index, &ignored, repeated);
        }
        lastRepeatFields_ = base;
        return Flow::Normal;
    }
    if (name == QStringLiteral("*STATUS") || name == QStringLiteral("*LIST") || name == QStringLiteral("*CFOPEN")
        || name == QStringLiteral("*CFWRITE") || name == QStringLiteral("*CFCLOS")) {
        return Flow::Normal;
    }
    if (name.startsWith(QLatin1Char('*')) && name != QStringLiteral("*")) {
        if (name == QStringLiteral("*ASK")) throw ApdlError(QStringLiteral("*ASK 需要交互输入，无法在导入时执行"));
        unsupported(name);
        return Flow::Normal;
    }

    // ---- processors and analysis
    if (name == QStringLiteral("/PREP7")) { processor_ = Processor::Prep7; return Flow::Normal; }
    if (name == QStringLiteral("/SOLU")) { processor_ = Processor::Solution; return Flow::Normal; }
    if (name == QStringLiteral("/POST1") || name == QStringLiteral("/POST26")) { processor_ = Processor::Post; return Flow::Normal; }
    if (name.startsWith(QStringLiteral("/AUX"))) { processor_ = Processor::Aux; return Flow::Normal; }
    if (name == QStringLiteral("FINISH")) { processor_ = Processor::Begin; return Flow::Normal; }
    if (name == QStringLiteral("/CLEAR")) {
        resetDatabase();
        params_.clear();
        processor_ = Processor::Begin;
        return Flow::Normal;
    }
    if (name == QStringLiteral("/UNITS")) { cmdUnits(f); return Flow::Normal; }
    if (name == QStringLiteral("SOLVE")) {
        ++solveCount_;
        snapshotLoads(QString());
        return Flow::Normal;
    }
    if (name == QStringLiteral("LSWRITE")) {
        snapshotLoads(QStringLiteral("，LSWRITE"));
        return Flow::Normal;
    }
    if (name == QStringLiteral("LSSOLVE")) {
        ++solveCount_;
        return Flow::Normal;
    }
    if (name == QStringLiteral("ANTYPE")) {
        antype_ = label(f, 1).isEmpty() ? QStringLiteral("0") : label(f, 1);
        return Flow::Normal;
    }
    if (name == QStringLiteral("UPCOORD")) {
        ++upcoordCount_;
        return Flow::Normal;
    }
    if (name == QStringLiteral("RESUME")) {
        unsupported(name, QStringLiteral("二进制数据库无法读取"));
        return Flow::Normal;
    }

    // ---- geometry
    if (name == QStringLiteral("N")) {
        if (field(f, 1).toUpper().startsWith(QStringLiteral("R5"))) {
            // Old CDWRITE form N,R5.3,LOC,id,x,y,z
            const int id = integer(f, 3, 0);
            if (id > 0) nodes_[id] = NodeRec{Vec3(number(f, 4), number(f, 5), number(f, 6)), true};
            return Flow::Normal;
        }
        cmdNode(f);
        return Flow::Normal;
    }
    if (name == QStringLiteral("NGEN")) { cmdNgen(f); return Flow::Normal; }
    if (name == QStringLiteral("FILL")) { cmdFill(f); return Flow::Normal; }
    if (name == QStringLiteral("NMODIF") || name == QStringLiteral("KMODIF")) {
        const bool kp = name == QStringLiteral("KMODIF");
        const int id = integer(f, 1);
        Vec3 global = kp ? kpCoordinate(id) : nodeCoordinate(id);
        Vec3 local = toLocal(global, activeCsys_);
        for (int c = 0; c < 3; ++c) {
            if (!blank(f, 2 + c)) local(c) = number(f, 2 + c);
        }
        global = toGlobal(local, activeCsys_);
        if (kp) kps_.at(id).x = global; else nodes_.at(id).x = global;
        return Flow::Normal;
    }
    if (name == QStringLiteral("NDELE")) {
        std::set<int> used;
        for (const auto& [id, e] : elems_) used.insert(e.nodes.begin(), e.nodes.end());
        for (int id : entityList(EntityKind::Node, f, 1, 2, 3)) {
            if (used.count(id) == 0) nodes_.erase(id);
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("E") || name == QStringLiteral("EN")) {
        if (field(f, 1).toUpper().startsWith(QStringLiteral("R5"))) {
            unsupported(name + QStringLiteral(",R5"), QStringLiteral("旧版 CDB 单元格式"));
            return Flow::Normal;
        }
        cmdElement(f, name == QStringLiteral("EN"));
        lastRepeatFields_ = f;
        return Flow::Normal;
    }
    if (name == QStringLiteral("EMORE")) {
        const auto it = elems_.find(lastElement_);
        if (it == elems_.end()) throw ApdlError(QStringLiteral("EMORE 之前没有单元"));
        for (int i = 1; i <= 8; ++i) {
            if (blank(f, i)) continue;
            const int node = integer(f, i);
            if (node > 0 && nodes_.count(node) == 0) throw ApdlError(QStringLiteral("节点 %1 不存在").arg(node));
            it->second.nodes.push_back(node);
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("EGEN")) { cmdEgen(f); return Flow::Normal; }
    if (name == QStringLiteral("EMODIF")) { cmdEmodif(f); return Flow::Normal; }
    if (name == QStringLiteral("EDELE")) {
        for (int id : entityList(EntityKind::Element, f, 1, 2, 3)) {
            const ElemRec& e = elems_.at(id);
            if (e.line > 0 && lines_.count(e.line)) {
                auto& list = lines_.at(e.line).elems;
                list.erase(std::remove(list.begin(), list.end(), id), list.end());
            }
            if (e.area > 0 && areas_.count(e.area)) {
                auto& list = areas_.at(e.area).elems;
                list.erase(std::remove(list.begin(), list.end(), id), list.end());
            }
            inistate_.erase(id);
            elems_.erase(id);
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("K")) { cmdKeypoint(f); lastRepeatFields_ = f; return Flow::Normal; }
    if (name == QStringLiteral("KGEN")) { cmdKgen(f); return Flow::Normal; }
    if (name == QStringLiteral("KFILL")) { cmdKfill(f); return Flow::Normal; }
    if (name == QStringLiteral("KDELE")) {
        std::set<int> used;
        for (const auto& [id, l] : lines_) { used.insert(l.k1); used.insert(l.k2); }
        for (int id : entityList(EntityKind::Keypoint, f, 1, 2, 3)) {
            if (used.count(id) == 0) kps_.erase(id);
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("L") || name == QStringLiteral("LSTR")) {
        cmdLine(f, name == QStringLiteral("LSTR"));
        lastRepeatFields_ = f;
        return Flow::Normal;
    }
    if (name == QStringLiteral("LDIV")) { cmdLdiv(f); return Flow::Normal; }
    if (name == QStringLiteral("LDELE")) {
        std::set<int> used;
        for (const auto& [id, a] : areas_) used.insert(a.lines.begin(), a.lines.end());
        for (int id : entityList(EntityKind::Line, f, 1, 2, 3)) {
            if (used.count(id) == 0 && lines_.at(id).elems.empty()) lines_.erase(id);
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("A")) { cmdArea(f); return Flow::Normal; }
    if (name == QStringLiteral("AL")) { cmdAreaFromLines(f); return Flow::Normal; }
    if (name == QStringLiteral("ADELE")) {
        for (int id : entityList(EntityKind::Area, f, 1, 2, 3)) {
            if (!areas_.at(id).meshed) areas_.erase(id);
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("LESIZE")) { cmdLesize(f); return Flow::Normal; }
    if (name == QStringLiteral("ESIZE")) {
        esizeSize_ = number(f, 1, 0.0);
        esizeDiv_ = integer(f, 2, 0);
        return Flow::Normal;
    }
    if (name == QStringLiteral("DESIZE")) {
        if (label(f, 1) == QStringLiteral("DEFA")) {
            desizeMinL_ = 3;
            desizeMinH_ = 2;
        } else {
            if (const std::optional<int> v = optInteger(f, 1); v && *v > 0) desizeMinL_ = *v;
            if (const std::optional<int> v = optInteger(f, 2); v && *v > 0) desizeMinH_ = *v;
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("SMRTSIZE")) {
        note(QStringLiteral("smrtsize"), QStringLiteral("SMRTSIZE 智能网格尺寸被忽略，按 LESIZE/ESIZE/DESIZE 规则划分。"));
        return Flow::Normal;
    }
    if (name == QStringLiteral("LATT")) { cmdLatt(f); return Flow::Normal; }
    if (name == QStringLiteral("AATT")) { cmdAatt(f); return Flow::Normal; }
    if (name == QStringLiteral("KATT")) { cmdKatt(f); return Flow::Normal; }
    if (name == QStringLiteral("LMESH")) {
        meshLines(entityList(EntityKind::Line, f, 1, 2, 3));
        return Flow::Normal;
    }
    if (name == QStringLiteral("AMESH")) {
        for (int id : entityList(EntityKind::Area, f, 1, 2, 3)) {
            try {
                meshArea(id);
            } catch (const ApdlError& error) {
                errors_.add(QStringLiteral("%1  AMESH 面 %2（%3）").arg(here()).arg(id).arg(error.message()));
            }
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("KMESH")) { cmdKmesh(f); return Flow::Normal; }
    if (name == QStringLiteral("MSHAPE")) { mshape_ = integer(f, 1, 0); return Flow::Normal; }
    if (name == QStringLiteral("MSHKEY")) { return Flow::Normal; }
    if (name == QStringLiteral("NUMMRG")) { cmdNummrg(f); return Flow::Normal; }
    if (name == QStringLiteral("NUMCMP") || name == QStringLiteral("NUMSTR") || name == QStringLiteral("NUMOFF")) {
        const QString lab = label(f, 1);
        if (name == QStringLiteral("NUMSTR") && lab == QStringLiteral("DEFA")) {
            numstrNode_ = numstrElem_ = numstrKp_ = numstrLine_ = numstrArea_ = 1;
            return Flow::Normal;
        }
        std::vector<EntityKind> kinds;
        if (lab == QStringLiteral("ALL")) {
            kinds = {EntityKind::Node, EntityKind::Element, EntityKind::Keypoint, EntityKind::Line, EntityKind::Area};
        } else if (const std::optional<EntityKind> kind = entityKindFromLabel(lab)) {
            kinds = {*kind};
        } else {
            note(QStringLiteral("num-") + lab, QStringLiteral("%1,%2 被忽略。").arg(name, lab));
            return Flow::Normal;
        }
        for (EntityKind kind : kinds) {
            if (name == QStringLiteral("NUMCMP")) {
                compressNumbers(kind);
            } else if (name == QStringLiteral("NUMOFF")) {
                offsetNumbers(kind, integer(f, 2, 0));
            } else {
                const int value = std::max(1, integer(f, 2, 1));
                switch (kind) {
                case EntityKind::Node: numstrNode_ = value; break;
                case EntityKind::Element: numstrElem_ = value; break;
                case EntityKind::Keypoint: numstrKp_ = value; break;
                case EntityKind::Line: numstrLine_ = value; break;
                case EntityKind::Area: numstrArea_ = value; break;
                }
            }
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("CSYS")) {
        const int id = integer(f, 1, 0);
        coordSystem(id);
        activeCsys_ = id;
        return Flow::Normal;
    }
    if (name == QStringLiteral("LOCAL")) {
        if (field(f, 1).toUpper().startsWith(QStringLiteral("R5"))) {
            unsupported(QStringLiteral("LOCAL,R5"), QStringLiteral("CDB 局部坐标系"));
            return Flow::Normal;
        }
        cmdLocal(f);
        return Flow::Normal;
    }
    if (name == QStringLiteral("CS") || name == QStringLiteral("CSKP")) {
        cmdCsFromPoints(f, name == QStringLiteral("CSKP"));
        return Flow::Normal;
    }
    if (name == QStringLiteral("CSDELE")) {
        const int id = integer(f, 1, 0);
        if (id > 10) csys_.erase(id);
        if (csys_.count(activeCsys_) == 0) activeCsys_ = 0;
        return Flow::Normal;
    }
    if (name == QStringLiteral("NBLOCK")) { cmdNblock(program, index, next, f); return Flow::Normal; }
    if (name == QStringLiteral("EBLOCK")) { cmdEblock(program, index, next, f); return Flow::Normal; }
    if (name == QStringLiteral("RLBLOCK")) { cmdRlblock(program, index, next, f); return Flow::Normal; }
    if (name == QStringLiteral("CMBLOCK")) { cmdCmblock(program, index, next, f); return Flow::Normal; }
    if (name == QStringLiteral("ETBLOCK")) { cmdEtblock(program, index, next, f); return Flow::Normal; }
    if (name.endsWith(QStringLiteral("BLOCK"))) {
        skipDataBlock(program, index, next);
        unsupported(name);
        return Flow::Normal;
    }

    // ---- attributes and properties
    if (name == QStringLiteral("ET")) { cmdEt(f); return Flow::Normal; }
    if (name == QStringLiteral("KEYOPT")) {
        const int type = integer(f, 1);
        const int knum = integer(f, 2);
        const auto it = ets_.find(type);
        if (it == ets_.end()) throw ApdlError(QStringLiteral("KEYOPT 的单元类型 %1 未定义").arg(type));
        if (knum < 1 || knum >= static_cast<int>(it->second.keyopt.size())) throw ApdlError(QStringLiteral("KEYOPT 序号无效"));
        it->second.keyopt[static_cast<std::size_t>(knum)] = integer(f, 3, 0);
        return Flow::Normal;
    }
    if (name == QStringLiteral("TYPE")) { attr_.type = integer(f, 1, 1); return Flow::Normal; }
    if (name == QStringLiteral("MAT")) { attr_.mat = integer(f, 1, 1); return Flow::Normal; }
    if (name == QStringLiteral("REAL")) { attr_.real = integer(f, 1, 1); return Flow::Normal; }
    if (name == QStringLiteral("ESYS")) { attr_.esys = integer(f, 1, 0); return Flow::Normal; }
    if (name == QStringLiteral("SECNUM")) { attr_.secnum = integer(f, 1, 1); return Flow::Normal; }
    if (name == QStringLiteral("MP")) { cmdMp(f); return Flow::Normal; }
    if (name == QStringLiteral("MPDATA")) { cmdMpdata(f); return Flow::Normal; }
    if (name == QStringLiteral("MPTEMP") || name == QStringLiteral("MPDELE")) return Flow::Normal;
    if (name == QStringLiteral("TB") || name == QStringLiteral("TBDATA") || name == QStringLiteral("TBTEMP")
        || name == QStringLiteral("TBPT")) {
        note(QStringLiteral("tb"), QStringLiteral("TB 非线性材料表被忽略，材料按线弹性导入。"));
        return Flow::Normal;
    }
    if (name == QStringLiteral("R") || name == QStringLiteral("RMORE")) {
        if (field(f, 1).toUpper().startsWith(QStringLiteral("R5"))) {
            unsupported(name + QStringLiteral(",R5"), QStringLiteral("旧版 CDB 实常数格式"));
            return Flow::Normal;
        }
        cmdReal(f);
        return Flow::Normal;
    }
    if (name == QStringLiteral("SECTYPE")) { cmdSectype(f); return Flow::Normal; }
    if (name == QStringLiteral("SECDATA")) { cmdSecdata(f); return Flow::Normal; }
    if (name == QStringLiteral("SECCONTROL")) {
        const auto it = sections_.find(currentSection_);
        if (it == sections_.end()) throw ApdlError(QStringLiteral("SECCONTROL 之前没有 SECTYPE"));
        it->second.control.clear();
        for (int i = 1; i < f.size(); ++i) it->second.control.push_back(number(f, i, 0.0));
        return Flow::Normal;
    }
    if (name == QStringLiteral("SECOFFSET")) {
        const auto it = sections_.find(currentSection_);
        if (it != sections_.end()) it->second.offset = label(f, 1);
        return Flow::Normal;
    }

    // ---- selection
    if (name == QStringLiteral("NSEL")) { cmdSelect(EntityKind::Node, f); return Flow::Normal; }
    if (name == QStringLiteral("ESEL")) { cmdSelect(EntityKind::Element, f); return Flow::Normal; }
    if (name == QStringLiteral("KSEL")) { cmdSelect(EntityKind::Keypoint, f); return Flow::Normal; }
    if (name == QStringLiteral("LSEL")) { cmdSelect(EntityKind::Line, f); return Flow::Normal; }
    if (name == QStringLiteral("ASEL")) { cmdSelect(EntityKind::Area, f); return Flow::Normal; }
    if (name == QStringLiteral("ALLSEL")) {
        for (auto& [id, e] : nodes_) e.sel = true;
        for (auto& [id, e] : elems_) e.sel = true;
        for (auto& [id, e] : kps_) e.sel = true;
        for (auto& [id, e] : lines_) e.sel = true;
        for (auto& [id, e] : areas_) e.sel = true;
        return Flow::Normal;
    }
    static const QSet<QString> linked = {QStringLiteral("NSLE"), QStringLiteral("ESLN"), QStringLiteral("NSLK"),
                                         QStringLiteral("KSLN"), QStringLiteral("NSLL"), QStringLiteral("ESLL"),
                                         QStringLiteral("KSLL"), QStringLiteral("LSLK"), QStringLiteral("LSLA"),
                                         QStringLiteral("ASLL"), QStringLiteral("ESLA"), QStringLiteral("NSLA")};
    if (linked.contains(name)) { cmdLinkedSelect(name, f); return Flow::Normal; }
    if (name == QStringLiteral("CM")) { cmdComponent(f); return Flow::Normal; }
    if (name == QStringLiteral("CMSEL")) { cmdCmsel(f); return Flow::Normal; }
    if (name == QStringLiteral("CMDELE")) { components_.remove(label(f, 1)); return Flow::Normal; }
    if (name == QStringLiteral("SELTOL")) { seltol_ = number(f, 1, 0.0); return Flow::Normal; }

    // ---- constraints, loads, initial state
    if (name == QStringLiteral("D")) { cmdDof(f, false); lastRepeatFields_ = f; return Flow::Normal; }
    if (name == QStringLiteral("DK")) { cmdDof(f, true); return Flow::Normal; }
    if (name == QStringLiteral("DDELE")) { cmdDofDelete(f, false); return Flow::Normal; }
    if (name == QStringLiteral("DKDELE")) { cmdDofDelete(f, true); return Flow::Normal; }
    if (name == QStringLiteral("DL")) { cmdDl(f); return Flow::Normal; }
    if (name == QStringLiteral("F")) { cmdForce(f, false); lastRepeatFields_ = f; return Flow::Normal; }
    if (name == QStringLiteral("FK")) { cmdForce(f, true); return Flow::Normal; }
    if (name == QStringLiteral("FDELE")) { cmdForceDelete(f, false); return Flow::Normal; }
    if (name == QStringLiteral("FKDELE")) { cmdForceDelete(f, true); return Flow::Normal; }
    if (name == QStringLiteral("FCUM")) {
        const QString op = label(f, 1);
        forceCumulation_ = op.isEmpty() ? QStringLiteral("REPL") : op;
        if (!blank(f, 2) && number(f, 2) != 1.0) {
            note(QStringLiteral("fcum-factor"), QStringLiteral("FCUM 的比例系数被忽略。"));
        }
        return Flow::Normal;
    }
    if (name == QStringLiteral("ACEL")) {
        acel_ = Vec3(number(f, 1, 0.0), number(f, 2, 0.0), number(f, 3, 0.0));
        return Flow::Normal;
    }
    if (name == QStringLiteral("TREF")) { referenceTemperature_ = number(f, 1, 0.0); return Flow::Normal; }
    if (name == QStringLiteral("TUNIF")) { uniformTemperature_ = number(f, 1, 0.0); return Flow::Normal; }
    if (name == QStringLiteral("BFUNIF")) {
        if (label(f, 1) == QStringLiteral("TEMP")) uniformTemperature_ = number(f, 2, 0.0);
        else unsupported(name + QLatin1Char(',') + label(f, 1));
        return Flow::Normal;
    }
    if (name == QStringLiteral("INISTATE")) { cmdInistate(f); return Flow::Normal; }
    if (name == QStringLiteral("CP")) { cmdCouple(f); return Flow::Normal; }
    if (name == QStringLiteral("CE")) { cmdConstraintEquation(f); return Flow::Normal; }
    if (unsupportedLoadCommands().contains(name)) {
        unsupported(name);
        return Flow::Normal;
    }
    if (silentCommands().contains(name)) {
        return Flow::Normal;
    }
    // ---- macros called by name, then everything else
    if (std::shared_ptr<Program> macro = findMacro(name)) {
        (void)macro;
        return callMacro(name, f, 1);
    }
    if (processor_ == Processor::Solution || processor_ == Processor::Post || processor_ == Processor::Aux) {
        ++ignoredByProcessor_[name];
        return Flow::Normal;
    }
    unsupported(name);
    return Flow::Normal;
}

// ---------------------------------------------------------------------------------------------
// *GET, *VGET, *VFILL, *VREAD

namespace {
bool isResultItem(const QString& item) {
    static const QSet<QString> items = {
        QStringLiteral("U"), QStringLiteral("ROT"), QStringLiteral("RF"), QStringLiteral("S"), QStringLiteral("EPEL"),
        QStringLiteral("EPTO"), QStringLiteral("EPPL"), QStringLiteral("EPTH"), QStringLiteral("PRIN"),
        QStringLiteral("F"), QStringLiteral("M"), QStringLiteral("TEMP"), QStringLiteral("SMISC"), QStringLiteral("NMISC"),
        QStringLiteral("ETAB"), QStringLiteral("FORC"), QStringLiteral("VOLU"), QStringLiteral("SENE"), QStringLiteral("HS"),
        QStringLiteral("V"), QStringLiteral("A"), QStringLiteral("PRES"), QStringLiteral("SVAR"), QStringLiteral("NL"),
        QStringLiteral("CONT"), QStringLiteral("SERR"), QStringLiteral("SDSG"), QStringLiteral("KENE"),
        QStringLiteral("BFE"), QStringLiteral("FMAG"), QStringLiteral("JHEAT"), QStringLiteral("TG"), QStringLiteral("TF")};
    return items.contains(item);
}

bool isResultEntity(const QString& entity) {
    static const QSet<QString> entities = {
        QStringLiteral("NSOL"), QStringLiteral("ESOL"), QStringLiteral("ETAB"), QStringLiteral("FSUM"),
        QStringLiteral("SSUM"), QStringLiteral("MODE"), QStringLiteral("FREQ"), QStringLiteral("PLNSOL"),
        QStringLiteral("PRNSOL"), QStringLiteral("PLESOL"), QStringLiteral("VARI"), QStringLiteral("SORT"),
        QStringLiteral("SECR"), QStringLiteral("RSYS"), QStringLiteral("PATH"), QStringLiteral("KCALC"),
        QStringLiteral("INTSRF"), QStringLiteral("CINT"), QStringLiteral("TBFT"), QStringLiteral("GRAPH")};
    return entities.contains(entity);
}
} // namespace

void ApdlInterpreter::cmdGet(const QStringList& f) {
    const QString target = field(f, 1);
    static const QRegularExpression re(QStringLiteral("^([A-Za-z_][A-Za-z0-9_]*)\\s*(?:\\((.*)\\))?$"));
    const QRegularExpressionMatch match = re.match(target);
    if (!match.hasMatch()) throw ApdlError(QStringLiteral("*GET 目标参数名无效"));
    const QString entity = label(f, 2);
    const double value = getValue(entity, f);
    const QString name = match.captured(1).toUpper();
    if (match.captured(2).trimmed().isEmpty()) {
        setScalar(name, value);
        return;
    }
    Param& p = arrayParam(name);
    const qsizetype off = p.offset(subscriptIndices(match.captured(2)));
    if (off < 0 || p.kind != Param::Kind::Array) throw ApdlError(QStringLiteral("*GET 目标数组下标越界"));
    p.numbers[static_cast<std::size_t>(off)] = value;
}

double ApdlInterpreter::getValue(const QString& entity, const QStringList& f) {
    const QString item1 = label(f, 4);
    const QString it1 = label(f, 5);
    if (isResultEntity(entity)) {
        return kUnknown;
    }
    auto numInfo = [&](const auto& map) -> double {
        double maxId = 0.0, minId = 0.0;
        int count = 0;
        for (const auto& [id, e] : map) {
            if (!e.sel) continue;
            if (count == 0 || id > maxId) maxId = id;
            if (count == 0 || id < minId) minId = id;
            ++count;
        }
        if (item1 == QStringLiteral("COUNT")) return count;
        if (item1 == QStringLiteral("NUM")) {
            if (it1 == QStringLiteral("MAX")) return maxId;
            if (it1 == QStringLiteral("MIN")) return minId;
            if (it1 == QStringLiteral("COUNT")) return count;
            if (it1 == QStringLiteral("MAXD")) return map.empty() ? 0.0 : map.rbegin()->first;
            if (it1 == QStringLiteral("MIND")) return map.empty() ? 0.0 : map.begin()->first;
        }
        throw ApdlError(QStringLiteral("*GET,%1,0,%2,%3 不支持").arg(entity, item1, it1));
    };
    auto component = [&]() {
        if (it1 == QStringLiteral("X")) return 0;
        if (it1 == QStringLiteral("Y")) return 1;
        if (it1 == QStringLiteral("Z")) return 2;
        throw ApdlError(QStringLiteral("LOC 分量 %1 无效").arg(it1));
    };
    auto nextHigher = [&](const auto& map, int id, bool higher) -> double {
        if (higher) {
            for (auto it = map.upper_bound(id); it != map.end(); ++it) if (it->second.sel) return it->first;
        } else {
            for (auto it = std::make_reverse_iterator(map.lower_bound(id)); it != map.rend(); ++it) if (it->second.sel) return it->first;
        }
        return 0.0;
    };
    const int id = blank(f, 3) ? 0 : (entity == QStringLiteral("PARM") || entity == QStringLiteral("COMP") ? 0 : integer(f, 3, 0));
    if (entity == QStringLiteral("NODE")) {
        if (id == 0 && (item1 == QStringLiteral("NUM") || item1 == QStringLiteral("COUNT"))) return numInfo(nodes_);
        if (item1 == QStringLiteral("LOC")) return toLocal(nodeCoordinate(id), activeCsys_)(component());
        if (item1 == QStringLiteral("NSEL")) return nodes_.count(id) ? (nodes_.at(id).sel ? 1.0 : -1.0) : 0.0;
        if (item1 == QStringLiteral("NXTH") || item1 == QStringLiteral("NXTL")) return nextHigher(nodes_, id, item1 == QStringLiteral("NXTH"));
        if (isResultItem(item1)) return kUnknown;
    } else if (entity == QStringLiteral("ELEM")) {
        if (id == 0 && (item1 == QStringLiteral("NUM") || item1 == QStringLiteral("COUNT"))) return numInfo(elems_);
        const auto it = elems_.find(id);
        if (item1 == QStringLiteral("ESEL")) return it == elems_.end() ? 0.0 : (it->second.sel ? 1.0 : -1.0);
        if (item1 == QStringLiteral("NXTH") || item1 == QStringLiteral("NXTL")) return nextHigher(elems_, id, item1 == QStringLiteral("NXTH"));
        if (isResultItem(item1)) return kUnknown;
        if (it == elems_.end()) throw ApdlError(QStringLiteral("单元 %1 不存在").arg(id));
        if (item1 == QStringLiteral("NODE")) {
            const int pos = integer(f, 5, 1);
            return pos >= 1 && pos <= static_cast<int>(it->second.nodes.size()) ? it->second.nodes[static_cast<std::size_t>(pos - 1)] : 0.0;
        }
        if (item1 == QStringLiteral("ATTR")) {
            if (it1 == QStringLiteral("MAT")) return it->second.attr.mat;
            if (it1 == QStringLiteral("TYPE")) return it->second.attr.type;
            if (it1 == QStringLiteral("REAL")) return it->second.attr.real;
            if (it1 == QStringLiteral("ESYS")) return it->second.attr.esys;
            if (it1 == QStringLiteral("SECN") || it1 == QStringLiteral("SECNUM")) return it->second.attr.secnum;
        }
        if (item1 == QStringLiteral("CENT")) {
            Vec3 c = Vec3::Zero();
            for (int n : it->second.nodes) c += nodeCoordinate(n);
            return toLocal(c / static_cast<double>(std::max<std::size_t>(1, it->second.nodes.size())), activeCsys_)(component());
        }
        if (item1 == QStringLiteral("LENG") && it->second.nodes.size() >= 2) {
            return (nodeCoordinate(it->second.nodes[1]) - nodeCoordinate(it->second.nodes[0])).norm();
        }
    } else if (entity == QStringLiteral("KP")) {
        if (id == 0 && (item1 == QStringLiteral("NUM") || item1 == QStringLiteral("COUNT"))) return numInfo(kps_);
        if (item1 == QStringLiteral("LOC")) return toLocal(kpCoordinate(id), activeCsys_)(component());
        if (item1 == QStringLiteral("KSEL")) return kps_.count(id) ? (kps_.at(id).sel ? 1.0 : -1.0) : 0.0;
        if (item1 == QStringLiteral("NXTH") || item1 == QStringLiteral("NXTL")) return nextHigher(kps_, id, item1 == QStringLiteral("NXTH"));
        if (item1 == QStringLiteral("ATTR") && it1 == QStringLiteral("NODE")) return kps_.count(id) ? kps_.at(id).node : 0;
    } else if (entity == QStringLiteral("LINE")) {
        if (id == 0 && (item1 == QStringLiteral("NUM") || item1 == QStringLiteral("COUNT"))) return numInfo(lines_);
        const auto it = lines_.find(id);
        if (item1 == QStringLiteral("LSEL")) return it == lines_.end() ? 0.0 : (it->second.sel ? 1.0 : -1.0);
        if (it == lines_.end()) throw ApdlError(QStringLiteral("线 %1 不存在").arg(id));
        if (item1 == QStringLiteral("KP")) return integer(f, 5, 1) == 2 ? it->second.k2 : it->second.k1;
        if (item1 == QStringLiteral("LENG")) return lineLength(it->second);
        if (item1 == QStringLiteral("ATTR")) {
            if (it1 == QStringLiteral("NDIV")) return it->second.ndiv;
            if (it1 == QStringLiteral("NNOD")) return static_cast<double>(it->second.nodes.size());
            if (it1 == QStringLiteral("NELM")) return static_cast<double>(it->second.elems.size());
            const Attr a = it->second.latt.resolve(Attr{0, 0, 0, 0, 0});
            if (it1 == QStringLiteral("MAT")) return a.mat;
            if (it1 == QStringLiteral("TYPE")) return a.type;
            if (it1 == QStringLiteral("REAL")) return a.real;
            if (it1 == QStringLiteral("ESYS")) return a.esys;
            if (it1 == QStringLiteral("SECN")) return a.secnum;
        }
    } else if (entity == QStringLiteral("AREA")) {
        if (id == 0 && (item1 == QStringLiteral("NUM") || item1 == QStringLiteral("COUNT"))) return numInfo(areas_);
        if (item1 == QStringLiteral("ASEL")) return areas_.count(id) ? (areas_.at(id).sel ? 1.0 : -1.0) : 0.0;
    } else if (entity == QStringLiteral("ACTIVE")) {
        if (item1 == QStringLiteral("CSYS")) return activeCsys_;
        if (item1 == QStringLiteral("TYPE")) return attr_.type;
        if (item1 == QStringLiteral("MAT")) return attr_.mat;
        if (item1 == QStringLiteral("REAL")) return attr_.real;
        if (item1 == QStringLiteral("ESYS")) return attr_.esys;
        if (item1 == QStringLiteral("SECN")) return attr_.secnum;
        return kUnknown;
    } else if (entity == QStringLiteral("PARM")) {
        const QString parm = label(f, 3);
        const auto it = params_.constFind(parm);
        if (item1 == QStringLiteral("TYPE")) {
            if (it == params_.constEnd()) return -1.0;
            switch (it->kind) {
            case Param::Kind::Number: return 0.0;
            case Param::Kind::Array: return it->table ? 2.0 : 1.0;
            case Param::Kind::Text: return 3.0;
            case Param::Kind::TextArray: return 4.0;
            }
        }
        if (item1 == QStringLiteral("DIM") && it != params_.constEnd()) {
            if (it1 == QStringLiteral("X")) return it->dims[0];
            if (it1 == QStringLiteral("Y")) return it->dims[1];
            if (it1 == QStringLiteral("Z")) return it->dims[2];
        }
    } else if (entity == QStringLiteral("COMP")) {
        const QString name = label(f, 3);
        const auto it = components_.constFind(name);
        if (item1 == QStringLiteral("TYPE")) {
            if (it == components_.constEnd()) return 0.0;
            switch (it->kind) {
            case EntityKind::Node: return 1.0;
            case EntityKind::Element: return 2.0;
            case EntityKind::Keypoint: return 6.0;
            case EntityKind::Line: return 7.0;
            case EntityKind::Area: return 8.0;
            }
        }
    } else if (entity == QStringLiteral("ETYP")) {
        const auto it = ets_.find(id);
        if (item1 == QStringLiteral("ATTR") && it1 == QStringLiteral("ENAM") && it != ets_.end()) {
            return QString(it->second.name).remove(QRegularExpression(QStringLiteral("[^0-9]"))).toDouble();
        }
    } else if (entity == QStringLiteral("RCON")) {
        const auto it = reals_.find(id);
        const int pos = integer(f, 5, 1);
        if (item1 == QStringLiteral("CONST") && it != reals_.end()) {
            return pos >= 1 && pos <= static_cast<int>(it->second.size()) ? it->second[static_cast<std::size_t>(pos - 1)] : 0.0;
        }
    } else if (entity == QStringLiteral("MAT")) {
        const auto it = mats_.find(id);
        if (it != mats_.end() && it->second.contains(item1)) return it->second.value(item1);
        return 0.0;
    } else if (entity == QStringLiteral("SECP") || entity == QStringLiteral("LINK")) {
        const auto it = sections_.find(id);
        if (it != sections_.end() && item1 == QStringLiteral("PROP") && it1 == QStringLiteral("AREA")) {
            if (it->second.type == QStringLiteral("LINK")) return it->second.data.empty() ? 0.0 : it->second.data.front();
            const SectionProps props = beamSectionProps(it->second);
            if (props.ok) return props.area;
        }
    }
    throw ApdlError(QStringLiteral("*GET,%1,%2,%3,%4 不支持").arg(entity, field(f, 3), item1, it1));
}

void ApdlInterpreter::cmdVget(const QStringList& f) {
    static const QRegularExpression re(QStringLiteral("^([A-Za-z_][A-Za-z0-9_]*)\\s*(?:\\((.*)\\))?$"));
    const QRegularExpressionMatch match = re.match(field(f, 1));
    if (!match.hasMatch()) throw ApdlError(QStringLiteral("*VGET 目标数组无效"));
    Param& p = arrayParam(match.captured(1));
    std::array<int, 3> index = match.captured(2).trimmed().isEmpty() ? std::array<int, 3>{1, 1, 1} : subscriptIndices(match.captured(2));
    const int rows = p.dims[0] - index[0] + 1;
    if (rows <= 0) throw ApdlError(QStringLiteral("*VGET 起始下标越界"));
    const QString entity = label(f, 2);
    const int start = blank(f, 3) ? 1 : integer(f, 3, 1);
    const QString item1 = label(f, 4);
    const QString it1 = label(f, 5);
    std::vector<double> values(static_cast<std::size_t>(rows), 0.0);
    auto listIds = [&](EntityKind kind) {
        const std::vector<int> ids = selectedIds(kind);
        for (std::size_t r = 0; r < values.size() && r < ids.size(); ++r) values[r] = ids[r];
    };
    if (entity == QStringLiteral("NODE") && item1 == QStringLiteral("NLIST")) listIds(EntityKind::Node);
    else if (entity == QStringLiteral("ELEM") && item1 == QStringLiteral("ELIST")) listIds(EntityKind::Element);
    else if (entity == QStringLiteral("KP") && item1 == QStringLiteral("KLIST")) listIds(EntityKind::Keypoint);
    else if (entity == QStringLiteral("LINE") && item1 == QStringLiteral("LLIST")) listIds(EntityKind::Line);
    else if (entity == QStringLiteral("AREA") && item1 == QStringLiteral("ALIST")) listIds(EntityKind::Area);
    else if ((entity == QStringLiteral("NODE") || entity == QStringLiteral("KP")) && item1 == QStringLiteral("LOC")) {
        const int c = it1 == QStringLiteral("X") ? 0 : (it1 == QStringLiteral("Y") ? 1 : 2);
        for (int r = 0; r < rows; ++r) {
            const int id = start + r;
            if (entity == QStringLiteral("NODE") && nodes_.count(id)) values[static_cast<std::size_t>(r)] = toLocal(nodes_.at(id).x, activeCsys_)(c);
            if (entity == QStringLiteral("KP") && kps_.count(id)) values[static_cast<std::size_t>(r)] = toLocal(kps_.at(id).x, activeCsys_)(c);
        }
    } else if (entity == QStringLiteral("ELEM") && (item1 == QStringLiteral("ATTR") || item1 == QStringLiteral("NODE"))) {
        for (int r = 0; r < rows; ++r) {
            const auto it = elems_.find(start + r);
            if (it == elems_.end()) continue;
            double& out = values[static_cast<std::size_t>(r)];
            if (item1 == QStringLiteral("NODE")) {
                const int pos = integer(f, 5, 1);
                out = pos >= 1 && pos <= static_cast<int>(it->second.nodes.size()) ? it->second.nodes[static_cast<std::size_t>(pos - 1)] : 0.0;
            } else if (it1 == QStringLiteral("MAT")) out = it->second.attr.mat;
            else if (it1 == QStringLiteral("TYPE")) out = it->second.attr.type;
            else if (it1 == QStringLiteral("REAL")) out = it->second.attr.real;
            else if (it1 == QStringLiteral("ESYS")) out = it->second.attr.esys;
            else if (it1 == QStringLiteral("SECN") || it1 == QStringLiteral("SECNUM")) out = it->second.attr.secnum;
            else out = kUnknown;
        }
    } else {
        std::fill(values.begin(), values.end(), kUnknown);
    }
    for (int r = 0; r < rows; ++r) {
        std::array<int, 3> at = index;
        at[0] += r;
        const qsizetype off = p.offset(at);
        if (off >= 0 && p.kind == Param::Kind::Array) p.numbers[static_cast<std::size_t>(off)] = values[static_cast<std::size_t>(r)];
    }
}

void ApdlInterpreter::cmdVfill(const QStringList& f) {
    static const QRegularExpression re(QStringLiteral("^([A-Za-z_][A-Za-z0-9_]*)\\s*(?:\\((.*)\\))?$"));
    const QRegularExpressionMatch match = re.match(field(f, 1));
    if (!match.hasMatch()) throw ApdlError(QStringLiteral("*VFILL 目标数组无效"));
    Param& p = arrayParam(match.captured(1));
    const std::array<int, 3> index = match.captured(2).trimmed().isEmpty() ? std::array<int, 3>{1, 1, 1} : subscriptIndices(match.captured(2));
    const QString func = label(f, 2);
    std::vector<double> values;
    if (func == QStringLiteral("DATA")) {
        for (int i = 3; i < f.size(); ++i) values.push_back(number(f, i, 0.0));
    } else if (func == QStringLiteral("RAMP")) {
        const double c1 = number(f, 3, 0.0);
        const double c2 = number(f, 4, 0.0);
        for (int r = 0; r <= p.dims[0] - index[0]; ++r) values.push_back(c1 + r * c2);
    } else {
        throw ApdlError(QStringLiteral("*VFILL,%1 不支持").arg(func));
    }
    for (std::size_t r = 0; r < values.size(); ++r) {
        std::array<int, 3> at = index;
        at[0] += static_cast<int>(r);
        const qsizetype off = p.offset(at);
        if (off >= 0 && p.kind == Param::Kind::Array) p.numbers[static_cast<std::size_t>(off)] = values[r];
    }
}

void ApdlInterpreter::cmdVread(Program& program, int index, const QStringList& f) {
    if (index + 1 >= static_cast<int>(program.statements.size())) {
        throw ApdlError(QStringLiteral("*VREAD 后面缺少格式行"));
    }
    const std::vector<FortranItem> items = FortranFormatParser(program.statements[static_cast<std::size_t>(index + 1)].text).parse();
    bool numeric = false;
    for (const FortranItem& item : items) {
        numeric = numeric || item.kind == FortranItem::Kind::Real || item.kind == FortranItem::Kind::Integer;
    }
    if (!numeric) throw ApdlError(QStringLiteral("*VREAD 格式中没有数值字段"));
    static const QRegularExpression re(QStringLiteral("^([A-Za-z_][A-Za-z0-9_]*)\\s*(?:\\((.*)\\))?$"));
    const QRegularExpressionMatch match = re.match(field(f, 1));
    if (!match.hasMatch()) throw ApdlError(QStringLiteral("*VREAD 目标数组无效"));
    Param& p = arrayParam(match.captured(1));
    if (p.kind != Param::Kind::Array) throw ApdlError(QStringLiteral("*VREAD 只支持数值数组"));
    const std::array<int, 3> start = match.captured(2).trimmed().isEmpty() ? std::array<int, 3>{1, 1, 1} : subscriptIndices(match.captured(2));
    const QString fileName = unquote(field(f, 2));
    const QString path = resolveFile(field(f, 2), field(f, 3));
    if (path.isEmpty()) {
        throw FatalApdlError(QStringLiteral("%1：*VREAD 找不到数据文件 %2%3（请把它放在命令流同一文件夹）")
                                 .arg(here(), fileName.section(QRegularExpression(QStringLiteral("[\\\\/]")), -1),
                                      blank(f, 3) ? QString() : QStringLiteral(".") + unquote(field(f, 3))));
    }
    QString order = label(f, 5);
    if (order.isEmpty()) order = QStringLiteral("IJK");
    if (order.size() != 3 || !order.contains(QLatin1Char('I')) || !order.contains(QLatin1Char('J')) || !order.contains(QLatin1Char('K'))) {
        throw ApdlError(QStringLiteral("*VREAD 顺序标签 %1 无效").arg(order));
    }
    const std::array<int, 3> dimOf = {static_cast<int>(order.at(0).unicode() - 'I'), static_cast<int>(order.at(1).unicode() - 'I'),
                                      static_cast<int>(order.at(2).unicode() - 'I')};
    const int n1 = blank(f, 6) ? p.dims[static_cast<std::size_t>(dimOf[0])] - start[static_cast<std::size_t>(dimOf[0])] + 1 : integer(f, 6);
    const int n2 = std::max(1, integer(f, 7, 1));
    const int n3 = std::max(1, integer(f, 8, 1));
    const int skip = std::max(0, integer(f, 9, 0));
    if (n1 <= 0) throw ApdlError(QStringLiteral("*VREAD 读取数量无效"));
    QString error;
    const std::optional<QString> text = readTextFile(path, &error);
    if (!text) throw FatalApdlError(error);
    const QStringList lines = physicalLines(*text);
    if (!externalFiles_.contains(QFileInfo(path).fileName())) externalFiles_.push_back(QFileInfo(path).fileName());
    const std::size_t total = static_cast<std::size_t>(n1) * static_cast<std::size_t>(n2) * static_cast<std::size_t>(n3);
    std::vector<double> values;
    values.reserve(total);
    int line = skip;
    while (values.size() < total && line < lines.size()) {
        QString record = lines.at(line++);
        qsizetype pos = 0;
        for (const FortranItem& item : items) {
            if (values.size() >= total) break;
            switch (item.kind) {
            case FortranItem::Kind::Skip:
            case FortranItem::Kind::Alpha:
                pos += item.width;
                break;
            case FortranItem::Kind::NewRecord:
                if (line < lines.size()) {
                    record = lines.at(line++);
                    pos = 0;
                }
                break;
            case FortranItem::Kind::Real:
            case FortranItem::Kind::Integer:
                values.push_back(parseFortranNumber(takeFortranField(record, &pos, item.width), item.decimals,
                                                    item.kind == FortranItem::Kind::Integer)
                                     .value_or(0.0));
                break;
            }
        }
    }
    if (values.size() < total) {
        note(QStringLiteral("vread-short-") + path,
             QStringLiteral("*VREAD 文件 %1 只有 %2 个数值（需要 %3），不足部分按 0 处理。")
                 .arg(QFileInfo(path).fileName()).arg(values.size()).arg(total));
        values.resize(total, 0.0);
    }
    std::size_t k = 0;
    for (int c = 0; c < n3; ++c) {
        for (int b = 0; b < n2; ++b) {
            for (int a = 0; a < n1; ++a) {
                std::array<int, 3> at = start;
                at[static_cast<std::size_t>(dimOf[0])] += a;
                at[static_cast<std::size_t>(dimOf[1])] += b;
                at[static_cast<std::size_t>(dimOf[2])] += c;
                const qsizetype off = p.offset(at);
                if (off < 0) throw ApdlError(QStringLiteral("*VREAD 写入数组 %1 越界").arg(match.captured(1)));
                p.numbers[static_cast<std::size_t>(off)] = values[k++];
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// CGCS model

bool ApdlInterpreter::buildModel(gt::model::GuiModel& guiModel, QString* log) {
    mergeCoupledNodes();
    QStringList summary;
    summary << QStringLiteral("ANSYS APDL 导入：%1").arg(QFileInfo(mainFile_).fileName());

    // ---- units
    std::set<int> usedMaterials;
    for (const auto& [id, e] : elems_) {
        const auto et = ets_.find(e.attr.type);
        if (et == ets_.end()) continue;
        const ElemFamily family = elementFamily(et->second.name);
        if (family == ElemFamily::Link || family == ElemFamily::Beam || family == ElemFamily::Shell) usedMaterials.insert(e.attr.mat);
    }
    UnitScale units = units_;
    if (!units.declared) {
        double maxE = 0.0;
        double maxDensity = 0.0;
        for (int mat : usedMaterials) {
            const auto it = mats_.find(mat);
            if (it == mats_.end()) continue;
            maxE = std::max(maxE, it->second.value(QStringLiteral("EX"), 0.0));
            maxDensity = std::max(maxDensity, it->second.value(QStringLiteral("DENS"), 0.0));
        }
        if (maxE > 0.0 && maxE < 1.0e7 && maxDensity < 1.0e-4) {
            units.label = QStringLiteral("MPA");
            units.length = 1.0e-3;
            units.mass = 1.0e3;
            units.force = 1.0;
        }
    }
    const double L = units.length;
    const double S = units.stress();
    const double D = units.density();
    const double F = units.force;
    const double M = units.mass;

    auto prop = [&](int mat, const QString& name) -> std::optional<double> {
        const auto it = mats_.find(mat);
        if (it == mats_.end() || !it->second.contains(name)) return std::nullopt;
        return it->second.value(name);
    };
    int defaultModulusCount = 0;
    auto modulus = [&](int mat) {
        const std::optional<double> e = prop(mat, QStringLiteral("EX"));
        if (e && *e > 0.0) return *e * S;
        ++defaultModulusCount;
        return 2.06e11;
    };
    auto poisson = [&](int mat) {
        const std::optional<double> nu = prop(mat, QStringLiteral("PRXY")) ? prop(mat, QStringLiteral("PRXY")) : prop(mat, QStringLiteral("NUXY"));
        return std::clamp(nu.value_or(0.3), -0.49, 0.49);
    };
    auto density = [&](int mat) { return std::max(0.0, prop(mat, QStringLiteral("DENS")).value_or(0.0) * D); };
    auto realValue = [&](int set, std::size_t index) {
        const auto it = reals_.find(set);
        return it != reals_.end() && index < it->second.size() ? it->second[index] : 0.0;
    };
    auto coordinate = [&](int node) { return Vec3(nodes_.at(node).x * L); };

    // ---- elements
    std::vector<gt::model::Element> lineElements;
    std::vector<gt::model::BeamElement> beamElements;
    std::map<int, double> nodeMass;
    std::map<QString, int> skippedTypes;
    QHash<int, double> alphaByLineElement;
    QHash<int, double> alphaByBeam;
    int nextSynthetic = elems_.empty() ? 1 : elems_.rbegin()->first + 1;
    int cables = 0, struts = 0, membraneTriangles = 0, shellElements = 0;
    int prestressedLines = 0, prestressedMembranes = 0, istrnLines = 0;
    int defaultAreaCount = 0, defaultSectionCount = 0, defaultThicknessCount = 0, invalidElements = 0;
    int beamInitialStates = 0, anisotropicPrestress = 0, prestressFallback = 0, anisotropicMass = 0;
    int nonCentroidOffsets = 0;
    for (const auto& [id, e] : elems_) {
        const auto etIt = ets_.find(e.attr.type);
        if (etIt == ets_.end()) {
            ++skippedTypes[QStringLiteral("类型 %1 未定义").arg(e.attr.type)];
            continue;
        }
        const EtRec& et = etIt->second;
        const ElemFamily family = elementFamily(et.name);
        auto nodeOk = [&](int n) { return n > 0 && nodes_.count(n) > 0; };
        const auto stateIt = inistate_.find(id);
        if (family == ElemFamily::Link) {
            if (e.nodes.size() < 2 || !nodeOk(e.nodes[0]) || !nodeOk(e.nodes[1]) || e.nodes[0] == e.nodes[1]) {
                ++invalidElements;
                continue;
            }
            const auto sec = sections_.find(e.attr.secnum);
            const bool linkSection = et.name == QStringLiteral("LINK180") && sec != sections_.end() && sec->second.type == QStringLiteral("LINK");
            double area = linkSection ? (sec->second.data.empty() ? 0.0 : sec->second.data.front()) : realValue(e.attr.real, 0);
            if (!(area > 0.0)) {
                ++defaultAreaCount;
                area = 1.0e-4 / (L * L);
            }
            area *= L * L;
            const double E = modulus(e.attr.mat);
            const double ea = E * area;
            const Vec3 a = coordinate(e.nodes[0]);
            const Vec3 b = coordinate(e.nodes[1]);
            const double length = (b - a).norm();
            double force = 0.0;
            double restLength = length;
            if (stateIt != inistate_.end()) {
                const double eps = stateIt->second.stress ? stateIt->second.c[0] * S / E : stateIt->second.c[0];
                if (eps != 0.0 && 1.0 + eps > 1.0e-9) {
                    force = ea * eps;
                    restLength = length / (1.0 + eps);
                    ++prestressedLines;
                }
            } else if (et.name == QStringLiteral("LINK1") || et.name == QStringLiteral("LINK8") || et.name == QStringLiteral("LINK10")) {
                const double istrn = realValue(e.attr.real, 1);
                if (istrn != 0.0 && istrn < 1.0) {
                    restLength = length * (1.0 - istrn);
                    force = ea * (length - restLength) / restLength;
                    ++istrnLines;
                }
            }
            int tension = 0;  // 1 tension only, -1 compression only
            if (et.name == QStringLiteral("LINK10")) {
                tension = et.keyopt[3] == 1 ? -1 : 1;
            } else if (et.name == QStringLiteral("LINK180")) {
                const double key = linkSection && sec->second.control.size() >= 2 ? sec->second.control[1] : realValue(e.attr.real, 2);
                tension = key > 0.5 ? 1 : (key < -0.5 ? -1 : 0);
            }
            const bool cable = tension == 1 || (tension == 0 && force > 0.0);
            gt::model::Element element;
            element.id = id;
            element.name = QStringLiteral("ANSYS %1 %2").arg(et.name).arg(id);
            element.family = QStringLiteral("line");
            element.analysisType = 1;
            element.role = cable ? QStringLiteral("Cable") : QStringLiteral("Strut");
            element.subnodeIds = {e.nodes[0], e.nodes[1]};
            element.elasticModulus = E;
            element.area = area;
            element.density = density(e.attr.mat);
            element.poissonRatio = poisson(e.attr.mat);
            element.stiffness = ea;
            element.rhoOverE = E > 0.0 ? element.density / E : 0.0;
            element.forceValue = force;
            element.restLength = restLength;
            if (linkSection && !sec->second.name.isEmpty()) element.sectionName = sec->second.name;
            alphaByLineElement.insert(id, prop(e.attr.mat, QStringLiteral("ALPX")).value_or(0.0));
            lineElements.push_back(std::move(element));
            (cable ? cables : struts) += 1;
        } else if (family == ElemFamily::Beam) {
            const bool quadratic = isQuadraticLineElement(et.name);
            if (e.nodes.size() < (quadratic ? 3u : 2u) || !nodeOk(e.nodes[0]) || !nodeOk(e.nodes[1]) || e.nodes[0] == e.nodes[1]
                || (quadratic && !nodeOk(e.nodes[2]))) {
                ++invalidElements;
                continue;
            }
            SectionProps props;
            QString sectionName;
            const auto sec = sections_.find(e.attr.secnum);
            const bool sectionElement = et.name.endsWith(QStringLiteral("188")) || et.name.endsWith(QStringLiteral("189"))
                                        || et.name.endsWith(QStringLiteral("288")) || et.name.endsWith(QStringLiteral("289"))
                                        || et.name == QStringLiteral("ELBOW290");
            if (sectionElement && sec != sections_.end()) {
                props = beamSectionProps(sec->second);
                sectionName = sec->second.name.isEmpty() ? QStringLiteral("ANSYS SEC %1").arg(e.attr.secnum) : sec->second.name;
                if (!sec->second.offset.isEmpty() && sec->second.offset != QStringLiteral("CENT")) ++nonCentroidOffsets;
            } else if (et.name == QStringLiteral("BEAM4") || et.name == QStringLiteral("BEAM44") || et.name == QStringLiteral("BEAM3")) {
                props.area = realValue(e.attr.real, 0);
                props.iz = realValue(e.attr.real, 1);
                props.iy = et.name == QStringLiteral("BEAM3") ? props.iz : realValue(e.attr.real, 2);
                const double ixx = et.name == QStringLiteral("BEAM4") ? realValue(e.attr.real, 7)
                                                                      : (et.name == QStringLiteral("BEAM44") ? realValue(e.attr.real, 5) : 0.0);
                props.j = ixx > 0.0 ? ixx : props.iy + props.iz;
                props.ok = props.area > 0.0 && props.iy > 0.0 && props.iz > 0.0;
            } else if (et.name.startsWith(QStringLiteral("PIPE"))) {
                const double od = realValue(e.attr.real, 0);
                props = circularProps(od, std::max(0.0, od - 2.0 * realValue(e.attr.real, 1)));
            }
            if (!props.ok) {
                ++defaultSectionCount;
                props.area = 1.0e-4 / (L * L);
                props.iy = props.iz = props.j = 1.0e-8 / std::pow(L, 4.0);
                props.kind.clear();
            }
            const double E = modulus(e.attr.mat);
            // BEAM188 takes GXY (when given) for torsion and transverse shear; CGCS uses E/(2(1+nu)).
            double torsionScale = 1.0;
            if (const std::optional<double> gxy = prop(e.attr.mat, QStringLiteral("GXY")); gxy && *gxy > 0.0) {
                torsionScale = *gxy * S / (E / (2.0 * (1.0 + poisson(e.attr.mat))));
            }
            const Vec3 xi = coordinate(e.nodes[0]);
            const Vec3 xj = coordinate(e.nodes[1]);
            Vec3 axis = xj - xi;
            if (axis.norm() <= 1.0e-12) {
                ++invalidElements;
                continue;
            }
            axis.normalize();
            // ANSYS beam orientation: node K (or LATT KB) puts local z in the I-J-K plane,
            // otherwise local y is parallel to the global X-Y plane (global Y for vertical members).
            Vec3 localY = Vec3::Zero();
            std::optional<Vec3> towardK = e.orientation ? std::optional<Vec3>(*e.orientation * L) : std::nullopt;
            const std::size_t kIndex = static_cast<std::size_t>(beamOrientationNodeIndex(et.name));
            if (!towardK && e.nodes.size() > kIndex && nodeOk(e.nodes[kIndex])) towardK = coordinate(e.nodes[kIndex]) - xi;
            if (towardK) {
                Vec3 z = *towardK - axis * axis.dot(*towardK);
                if (z.norm() > 1.0e-9 * std::max(1.0, towardK->norm())) {
                    z.normalize();
                    localY = z.cross(axis).normalized();
                }
            }
            if (localY.squaredNorm() == 0.0) {
                const double horizontal = std::hypot(axis(0), axis(1));
                localY = horizontal <= 1.0e-4 * std::abs(axis(2)) ? Vec3(0.0, 1.0, 0.0) : Vec3(Vec3(-axis(1), axis(0), 0.0).normalized());
            }
            const double theta = et.name == QStringLiteral("BEAM4") ? realValue(e.attr.real, 5) : 0.0;
            if (theta != 0.0) {
                const Eigen::AngleAxisd rotation(theta * kDegToRad, Eigen::Vector3d(axis(0), axis(1), axis(2)));
                const Eigen::Vector3d rotated = rotation * Eigen::Vector3d(localY(0), localY(1), localY(2));
                localY = Vec3(rotated(0), rotated(1), rotated(2));
            }
            QJsonObject parameters;
            for (auto it = props.parameters.begin(); it != props.parameters.end(); ++it) {
                const bool lengthValue = it.value().isDouble() && !it.key().startsWith(QStringLiteral("shearFactor"));
                parameters.insert(it.key(), lengthValue ? QJsonValue(it.value().toDouble() * L) : it.value());
            }
            std::vector<std::pair<int, int>> segments;
            if (quadratic) {
                segments = {{e.nodes[0], e.nodes[2]}, {e.nodes[2], e.nodes[1]}};
            } else {
                segments = {{e.nodes[0], e.nodes[1]}};
            }
            for (std::size_t s = 0; s < segments.size(); ++s) {
                gt::model::BeamElement beam;
                beam.id = s == 0 ? id : nextSynthetic++;
                beam.name = QStringLiteral("ANSYS %1 %2").arg(et.name).arg(id);
                beam.startSubnodeId = segments[s].first;
                beam.endSubnodeId = segments[s].second;
                beam.referenceStart = coordinate(segments[s].first);
                beam.referenceEnd = coordinate(segments[s].second);
                beam.localYHint = localY;
                beam.elasticModulus = E;
                beam.area = props.area * L * L;
                beam.inertiaY = props.iy * std::pow(L, 4.0);
                beam.inertiaZ = props.iz * std::pow(L, 4.0);
                beam.torsionConstant = props.j * std::pow(L, 4.0) * torsionScale;
                beam.density = density(e.attr.mat);
                beam.poissonRatio = poisson(e.attr.mat);
                if (!props.kind.isEmpty()) {
                    beam.sectionLibraryKind = props.kind;
                    beam.sectionName = sectionName;
                }
                beam.sectionParameters = parameters;
                if (sectionElement && std::abs(torsionScale - 1.0) > 1.0e-12) {
                    beam.sectionParameters.insert(QStringLiteral("shearModulusScale"), torsionScale);
                }
                beam.enabled = true;
                alphaByBeam.insert(beam.id, prop(e.attr.mat, QStringLiteral("ALPX")).value_or(0.0));
                beamElements.push_back(std::move(beam));
            }
            if (stateIt != inistate_.end()) ++beamInitialStates;
        } else if (family == ElemFamily::Shell) {
            const bool membraneOnly = et.name == QStringLiteral("SHELL41")
                                      || ((et.name == QStringLiteral("SHELL63") || et.name == QStringLiteral("SHELL181")
                                           || et.name == QStringLiteral("SHELL281"))
                                          && et.keyopt[1] == 1);
            if (!membraneOnly) {
                ++skippedTypes[et.name + QStringLiteral("（弯曲壳）")];
                continue;
            }
            std::vector<int> corners;
            for (std::size_t k = 0; k < std::min<std::size_t>(4, e.nodes.size()); ++k) {
                const int n = e.nodes[k];
                if (nodeOk(n) && std::find(corners.begin(), corners.end(), n) == corners.end()) corners.push_back(n);
            }
            if (corners.size() < 3) {
                ++invalidElements;
                continue;
            }
            const auto sec = sections_.find(e.attr.secnum);
            double thickness = 0.0;
            if (sec != sections_.end() && sec->second.type == QStringLiteral("SHELL")) {
                for (double t : sec->second.layers) thickness += t;
            }
            if (!(thickness > 0.0)) {
                double sum = 0.0;
                int countPositive = 0;
                for (std::size_t k = 0; k < 4; ++k) {
                    const double t = realValue(e.attr.real, k);
                    if (t > 0.0) { sum += t; ++countPositive; }
                }
                thickness = countPositive > 0 ? sum / countPositive : 0.0;
            }
            if (!(thickness > 0.0)) {
                ++defaultThicknessCount;
                thickness = 1.0e-3 / L;
            }
            thickness *= L;
            const double E = modulus(e.attr.mat);
            const double nu = poisson(e.attr.mat);
            const double rho = density(e.attr.mat);
            double tension = 0.0;
            if (stateIt != inistate_.end()) {
                const auto& c = stateIt->second.c;
                double sx = c[0], sy = c[1], sxy = c[3];
                if (stateIt->second.stress) {
                    sx *= S; sy *= S; sxy *= S;
                } else {
                    const double factor = E / (1.0 - nu * nu);
                    const double ex = c[0], ey = c[1];
                    sx = factor * (ex + nu * ey);
                    sy = factor * (ey + nu * ex);
                    sxy = E / (2.0 * (1.0 + nu)) * c[3];
                }
                const double mean = 0.5 * (sx + sy);
                if (std::abs(sx - sy) > 0.05 * std::abs(mean) || std::abs(sxy) > 0.05 * std::abs(mean)) ++anisotropicPrestress;
                tension = mean * thickness;
                if (tension != 0.0) ++prestressedMembranes;
            }
            std::vector<std::array<int, 3>> triangles;
            if (corners.size() == 3) {
                triangles.push_back({corners[0], corners[1], corners[2]});
            } else {
                const bool acShorter = (coordinate(corners[0]) - coordinate(corners[2])).squaredNorm()
                                       <= (coordinate(corners[1]) - coordinate(corners[3])).squaredNorm();
                if (acShorter) {
                    triangles.push_back({corners[0], corners[1], corners[2]});
                    triangles.push_back({corners[0], corners[2], corners[3]});
                } else {
                    triangles.push_back({corners[0], corners[1], corners[3]});
                    triangles.push_back({corners[1], corners[2], corners[3]});
                }
            }
            bool first = true;
            for (const auto& tri : triangles) {
                const Vec3 p1 = coordinate(tri[0]), p2 = coordinate(tri[1]), p3 = coordinate(tri[2]);
                std::array<double, 3> metric = metricOf(p1, p2, p3);
                if (!validMetric(metric)) {
                    ++invalidElements;
                    continue;
                }
                if (tension != 0.0) {
                    std::array<double, 3> reference{};
                    if (gt::analysis::computeOrthotropicReferenceMetricFromIsotropicTension(
                            p1, p2, p3, tension, E, E, E / (2.0 * (1.0 + nu)), nu, thickness, 0.0, &reference)
                        && validMetric(reference)) {
                        metric = reference;
                    } else {
                        ++prestressFallback;
                    }
                }
                gt::model::Element membrane;
                membrane.id = first ? id : nextSynthetic++;
                first = false;
                membrane.name = QStringLiteral("ANSYS %1 %2").arg(et.name).arg(id);
                membrane.family = QStringLiteral("membrane");
                membrane.analysisType = 1;
                membrane.role = QStringLiteral("Membrane");
                membrane.subnodeIds = {tri[0], tri[1], tri[2]};
                membrane.elasticModulus = E;
                membrane.poissonRatio = nu;
                membrane.thickness = thickness;
                membrane.density = rho;
                membrane.stiffness = E * thickness;
                membrane.rhoOverE = E > 0.0 ? rho / E : 0.0;
                membrane.restLength = 0.0;
                membrane.referenceMetric = metric;
                lineElements.push_back(std::move(membrane));
                ++membraneTriangles;
            }
            ++shellElements;
        } else if (family == ElemFamily::Mass) {
            if (e.nodes.empty() || !nodeOk(e.nodes[0])) {
                ++invalidElements;
                continue;
            }
            double mass = realValue(e.attr.real, 0);
            if (et.keyopt[3] == 0) {
                const double mx = realValue(e.attr.real, 0), my = realValue(e.attr.real, 1), mz = realValue(e.attr.real, 2);
                mass = std::max({mx, my, mz});
                if (std::abs(mx - my) > 1.0e-12 * mass || std::abs(my - mz) > 1.0e-12 * mass) ++anisotropicMass;
            }
            nodeMass[e.nodes[0]] += mass * M;
        } else if (family != ElemFamily::Auxiliary) {
            ++skippedTypes[et.name];
        }
    }

    // ---- nodes
    std::set<int> usedNodes;
    for (const auto& element : lineElements) usedNodes.insert(element.subnodeIds.begin(), element.subnodeIds.end());
    for (const auto& beam : beamElements) {
        usedNodes.insert(beam.startSubnodeId);
        usedNodes.insert(beam.endSubnodeId);
    }
    std::vector<gt::model::GeneralizedNode> nodes;
    nodes.reserve(usedNodes.size());
    double totalMass = 0.0;
    int massNodes = 0, unattachedMasses = 0;
    for (int id : usedNodes) {
        const Vec3 x = coordinate(id);
        gt::model::Subnode subnode;
        subnode.id = id;
        subnode.name = QStringLiteral("N%1").arg(id);
        subnode.preciseLocalCoord = x;
        subnode.localCoord = QVector3D(static_cast<float>(x(0)), static_cast<float>(x(1)), static_cast<float>(x(2)));
        gt::model::GeneralizedNode node;
        node.id = id;
        node.name = QStringLiteral("ANSYS Node %1").arg(id);
        node.kind = QStringLiteral("Single node");
        if (const auto it = nodeMass.find(id); it != nodeMass.end()) {
            node.mass = static_cast<float>(it->second);
            totalMass += it->second;
            ++massNodes;
        }
        node.subnodes.push_back(std::move(subnode));
        nodes.push_back(std::move(node));
    }
    for (const auto& [id, mass] : nodeMass) {
        (void)mass;
        if (usedNodes.count(id) == 0) ++unattachedMasses;
    }

    // ---- constraints (keypoint and line constraints act on the nodes meshed there)
    std::map<int, DofValues> constraintsByNode = nodalD_;
    int unmeshedKeypointConstraints = 0;
    auto mergeInto = [](DofValues& target, const DofValues& source) {
        for (std::size_t d = 0; d < 6; ++d) if (source[d]) target[d] = source[d];
    };
    for (const auto& [kp, values] : kpD_) {
        const auto it = kps_.find(kp);
        if (it != kps_.end() && it->second.node > 0 && nodes_.count(it->second.node)) mergeInto(constraintsByNode[it->second.node], values);
        else ++unmeshedKeypointConstraints;
    }
    for (const auto& [lineId, values] : lineD_) {
        const auto it = lines_.find(lineId);
        if (it == lines_.end()) continue;
        for (int n : it->second.nodes) mergeInto(constraintsByNode[n], values);
    }
    std::vector<gt::model::Constraint> constraints;
    int unattachedConstraints = 0;
    for (const auto& [nodeId, values] : constraintsByNode) {
        bool any = false;
        for (const auto& v : values) any = any || v.has_value();
        if (!any) continue;
        if (usedNodes.count(nodeId) == 0) {
            ++unattachedConstraints;
            continue;
        }
        const Vec3 x = coordinate(nodeId);
        gt::model::Constraint constraint;
        constraint.id = static_cast<int>(constraints.size()) + 1;
        constraint.name = QStringLiteral("ANSYS Support %1").arg(nodeId);
        constraint.type = QStringLiteral("Support");
        constraint.subnodeIds = {nodeId};
        Vec3 position = x;
        Vec3 rotation = Vec3::Zero();
        for (int d = 0; d < 3; ++d) {
            if (values[static_cast<std::size_t>(d)]) {
                constraint.fixedTranslations[static_cast<std::size_t>(d)] = true;
                position(d) += *values[static_cast<std::size_t>(d)] * L;
            }
            if (values[static_cast<std::size_t>(d + 3)]) {
                constraint.fixedRotations[static_cast<std::size_t>(d)] = true;
                rotation(d) = *values[static_cast<std::size_t>(d + 3)];
            }
        }
        constraint.precisePrescribedTranslation = position;
        constraint.prescribedTranslation = QVector3D(static_cast<float>(position(0)), static_cast<float>(position(1)), static_cast<float>(position(2)));
        constraint.precisePrescribedRotation = rotation;
        constraint.prescribedRotation = QVector3D(static_cast<float>(rotation(0)), static_cast<float>(rotation(1)), static_cast<float>(rotation(2)));
        constraints.push_back(std::move(constraint));
    }

    // ---- load groups: one per load step (SOLVE/LSWRITE) plus loads defined after the last one
    struct NamedLoads {
        QString name;
        std::map<int, DofValues> nodal;
    };
    auto nodalLoads = [&](const std::map<int, DofValues>& nodal, const std::map<int, DofValues>& keypoint) {
        std::map<int, DofValues> result = nodal;
        for (const auto& [kp, values] : keypoint) {
            const auto it = kps_.find(kp);
            if (it == kps_.end() || it->second.node <= 0) continue;
            DofValues& target = result[it->second.node];
            for (std::size_t d = 0; d < 6; ++d) {
                if (values[d]) target[d] = target[d].value_or(0.0) + *values[d];
            }
        }
        return result;
    };
    auto hasLoad = [](const std::map<int, DofValues>& map) {
        for (const auto& [id, values] : map) for (const auto& v : values) if (v && *v != 0.0) return true;
        return false;
    };
    std::vector<NamedLoads> loadSets;
    std::map<int, DofValues> previous;
    bool havePrevious = false;
    for (const LoadSnapshot& snapshot : snapshots_) {
        std::map<int, DofValues> loads = nodalLoads(snapshot.nodal, snapshot.keypoint);
        if (!hasLoad(loads) || (havePrevious && loads == previous)) {
            previous = loads;
            havePrevious = true;
            continue;
        }
        loadSets.push_back({QStringLiteral("ANSYS 荷载步 %1（%2）").arg(snapshot.step).arg(snapshot.analysis), loads});
        previous = loads;
        havePrevious = true;
    }
    {
        std::map<int, DofValues> loads = nodalLoads(nodalF_, kpF_);
        if (hasLoad(loads) && (!havePrevious || loads != previous)) {
            loadSets.push_back({snapshots_.empty() ? QStringLiteral("ANSYS 荷载") : QStringLiteral("ANSYS 荷载（最后一次求解之后定义）"), loads});
        }
    }
    std::vector<gt::model::LoadGroup> loadGroups;
    std::vector<gt::model::PointLoad> pointLoads;
    int momentEntries = 0, unattachedLoads = 0;
    for (const NamedLoads& set : loadSets) {
        const int groupId = static_cast<int>(loadGroups.size()) + 1;
        loadGroups.push_back(gt::model::LoadGroup{groupId, set.name, false});
        for (const auto& [nodeId, values] : set.nodal) {
            const Vec3 force(values[0].value_or(0.0) * F, values[1].value_or(0.0) * F, values[2].value_or(0.0) * F);
            for (std::size_t d = 3; d < 6; ++d) if (values[d] && *values[d] != 0.0) ++momentEntries;
            if (force.squaredNorm() == 0.0) continue;
            if (usedNodes.count(nodeId) == 0) {
                ++unattachedLoads;
                continue;
            }
            gt::model::PointLoad load;
            load.id = static_cast<int>(pointLoads.size()) + 1;
            load.name = QStringLiteral("%1 节点 %2").arg(set.name).arg(nodeId);
            load.targetSubnodeId = nodeId;
            load.groupId = groupId;
            load.preciseForce = force;
            load.force = QVector3D(static_cast<float>(force(0)), static_cast<float>(force(1)), static_cast<float>(force(2)));
            pointLoads.push_back(std::move(load));
        }
    }
    std::vector<gt::model::TemperatureLoad> temperatureLoads;
    if (uniformTemperature_ && std::abs(*uniformTemperature_ - referenceTemperature_) > 0.0) {
        const int groupId = static_cast<int>(loadGroups.size()) + 1;
        loadGroups.push_back(gt::model::LoadGroup{groupId, QStringLiteral("ANSYS 均匀温度"), false});
        std::map<double, gt::model::TemperatureLoad> byAlpha;
        for (auto it = alphaByLineElement.constBegin(); it != alphaByLineElement.constEnd(); ++it) {
            if (it.value() != 0.0) byAlpha[it.value()].targets.push_back({gt::model::TemperatureLoadTargetKind::LineElement, it.key()});
        }
        for (auto it = alphaByBeam.constBegin(); it != alphaByBeam.constEnd(); ++it) {
            if (it.value() != 0.0) byAlpha[it.value()].targets.push_back({gt::model::TemperatureLoadTargetKind::BeamElement, it.key()});
        }
        for (auto& [alpha, load] : byAlpha) {
            load.id = static_cast<int>(temperatureLoads.size()) + 1;
            load.name = QStringLiteral("ANSYS 温度 %1 → %2").arg(referenceTemperature_).arg(*uniformTemperature_);
            load.groupId = groupId;
            load.deltaTemperature = *uniformTemperature_ - referenceTemperature_;
            load.thermalExpansionCoefficient = alpha;
            temperatureLoads.push_back(std::move(load));
        }
    }
    if (loadGroups.empty()) {
        loadGroups.push_back(gt::model::LoadGroup{1, QStringLiteral("ANSYS Loads"), false});
    }

    // ---- summary
    if (units.declared) {
        summary << QStringLiteral("单位：/UNITS,%1（长度 1 = %2 m，力 1 = %3 N）。").arg(units.label).arg(units.length).arg(units.force);
    } else if (units.label == QStringLiteral("MPA")) {
        summary << QStringLiteral("单位：命令流未声明 /UNITS，按弹性模量与密度推断为 mm-N-t-MPa（坐标 ×0.001 转为 m）。请核对。");
    } else {
        summary << QStringLiteral("单位：命令流未声明 /UNITS，按国际单位（m、N、kg、Pa）导入。");
    }
    summary << QStringLiteral("解释执行 %1 条语句，宏调用 %2 次。").arg(executed_).arg(macroCalls_);
    if (!externalFiles_.isEmpty()) {
        summary << QStringLiteral("读取的外部文件：%1。").arg(externalFiles_.join(QStringLiteral("、")));
    }
    summary << QStringLiteral("ANSYS 数据库：节点 %1，单元 %2，关键点 %3，线 %4，面 %5。")
                   .arg(nodes_.size()).arg(elems_.size()).arg(kps_.size()).arg(lines_.size()).arg(areas_.size());
    summary << QStringLiteral("导入 CGCS：节点 %1，梁单元 %2，索/杆单元 %3（索 %4，杆 %5），膜三角形单元 %6（来自 %7 个 ANSYS 膜单元）。")
                   .arg(nodes.size()).arg(beamElements.size()).arg(cables + struts).arg(cables).arg(struts)
                   .arg(membraneTriangles).arg(shellElements);
    if (massNodes > 0) {
        summary << QStringLiteral("集中质量（MASS21）：%1 个节点，合计 %2 kg。").arg(massNodes).arg(totalMass, 0, 'g', 6);
    }
    summary << QStringLiteral("支座约束：%1 个节点；荷载组 %2 个，节点荷载 %3 个。")
                   .arg(constraints.size()).arg(loadGroups.size()).arg(pointLoads.size());
    if (prestressedLines + istrnLines + prestressedMembranes > 0) {
        summary << QStringLiteral("初始预应力：索杆单元 %1 个（INISTATE %2，LINK 实常数 ISTRN %3），膜单元 %4 个；已换算为 CGCS 的无应力长度/参考度量。")
                       .arg(prestressedLines + istrnLines).arg(prestressedLines).arg(istrnLines).arg(prestressedMembranes);
    }
    const int orphanNodes = static_cast<int>(nodes_.size()) - static_cast<int>(nodes.size());
    if (orphanNodes > 0) {
        summary << QStringLiteral("未被已导入单元引用的节点 %1 个未导入（梁方向节点、辅助节点等）。").arg(orphanNodes);
    }
    if (!skippedTypes.empty()) {
        QStringList parts;
        for (const auto& [name, count] : skippedTypes) parts << QStringLiteral("%1 ×%2").arg(name).arg(count);
        summary << QStringLiteral("未转换的单元：%1。").arg(parts.join(QStringLiteral("，")));
    }
    if (solveCount_ > 0 || !snapshots_.empty()) {
        summary << QStringLiteral("命令流含 %1 次求解（SOLVE/LSSOLVE），导入时不执行求解；各荷载步的节点荷载分别存为荷载组。").arg(solveCount_);
    }
    if (upcoordCount_ > 0) {
        summary << QStringLiteral("UPCOORD %1 次：ANSYS 用求解位移更新坐标，导入保留更新前的初始几何，可在 CGCS 中重新找形。").arg(upcoordCount_);
    }
    if (coupledNodeMerges_ > 0) {
        summary << QStringLiteral("CP/CE 耦合的重合节点 %1 个并入同一节点。").arg(coupledNodeMerges_);
    }
    if (couplingOffsets_ > 0) {
        summary << QStringLiteral("%1 个约束方程带常数项（如梁端锁定转角），导入时按刚性耦合处理，其预应力未导入。").arg(couplingOffsets_);
    }
    if (mergedNodeCount_ > 0) {
        summary << QStringLiteral("NUMMRG 合并重合节点 %1 个。").arg(mergedNodeCount_);
    }
    if (defaultSizedLines_ > 0) {
        summary << QStringLiteral("%1 条线没有 LESIZE/ESIZE，按 ANSYS DESIZE 默认每线 %2 段划分。").arg(defaultSizedLines_).arg(desizeMinL_);
    }
    if (areaFallbackMeshes_ > 0) {
        summary << QStringLiteral("%1 个面的对边划分数不一致，改用自由三角网格（节点/单元编号与 ANSYS 自由网格不同）。").arg(areaFallbackMeshes_);
    }
    if (acel_ && acel_->squaredNorm() > 0.0) {
        summary << QStringLiteral("ACEL 加速度 (%1, %2, %3)：未转为荷载，需要时请在 CGCS 分析设置中考虑自重。")
                       .arg((*acel_)(0)).arg((*acel_)(1)).arg((*acel_)(2));
    }
    if (beamInitialStates > 0) summary << QStringLiteral("梁单元上的 INISTATE %1 个被忽略。").arg(beamInitialStates);
    if (anisotropicPrestress > 0) summary << QStringLiteral("%1 个膜单元的初应力不等向，按双向平均值导入。").arg(anisotropicPrestress);
    if (prestressFallback > 0) summary << QStringLiteral("%1 个膜三角形无法由初应力反算参考度量，按无预应力导入。").arg(prestressFallback);
    if (anisotropicMass > 0) summary << QStringLiteral("%1 个 MASS21 各向质量不同，取最大值作为节点质量。").arg(anisotropicMass);
    if (defaultModulusCount > 0) summary << QStringLiteral("%1 处材料缺少 EX，按 2.06e11 Pa 处理。").arg(defaultModulusCount);
    if (defaultAreaCount > 0) summary << QStringLiteral("%1 个杆单元缺少截面积，按 1e-4 m² 处理。").arg(defaultAreaCount);
    if (defaultSectionCount > 0) summary << QStringLiteral("%1 个梁单元的截面无法识别，按默认截面处理。").arg(defaultSectionCount);
    if (defaultThicknessCount > 0) summary << QStringLiteral("%1 个膜单元缺少厚度，按 1 mm 处理。").arg(defaultThicknessCount);
    if (nonCentroidOffsets > 0) summary << QStringLiteral("%1 个梁单元的截面偏置（SECOFFSET）被忽略，按形心轴导入。").arg(nonCentroidOffsets);
    if (invalidElements > 0) summary << QStringLiteral("%1 个单元节点缺失或退化，已跳过。").arg(invalidElements);
    if (unattachedConstraints > 0 || unmeshedKeypointConstraints > 0) {
        summary << QStringLiteral("未导入的约束：%1 个节点不属于任何已导入单元，%2 个关键点约束所在关键点未划分网格。")
                       .arg(unattachedConstraints).arg(unmeshedKeypointConstraints);
    }
    if (unattachedLoads > 0) summary << QStringLiteral("%1 个节点荷载作用在未导入的节点上，已跳过。").arg(unattachedLoads);
    if (unattachedMasses > 0) summary << QStringLiteral("%1 个集中质量所在节点没有其他单元，已跳过。").arg(unattachedMasses);
    if (momentEntries > 0) summary << QStringLiteral("节点力矩（MX/MY/MZ）%1 项未导入。").arg(momentEntries);
    for (const QString& text : notes_) summary << text;
    if (!inistateRedefineSkipped_.empty()) {
        summary << QStringLiteral("%1 个单元的初始状态在后续命令中按求解结果重新定义，该部分无法复现，保留此前定义的数值。")
                       .arg(inistateRedefineSkipped_.size());
    }
    if (resultsDependent_.count > 0) {
        summary << QStringLiteral("依赖求解结果而跳过的语句 %1 条：").arg(resultsDependent_.count);
        resultsDependent_.appendTo(&summary);
    }
    if (!unsupported_.empty()) {
        QStringList parts;
        for (const auto& [name, entry] : unsupported_) parts << QStringLiteral("%1 ×%2（%3）").arg(name).arg(entry.first).arg(entry.second);
        summary << QStringLiteral("未支持而忽略的命令：%1。").arg(parts.join(QStringLiteral("；")));
    }
    if (!ignoredByProcessor_.empty()) {
        int total = 0;
        for (const auto& [name, count] : ignoredByProcessor_) total += count;
        summary << QStringLiteral("求解/后处理设置命令 %1 条未执行。").arg(total);
    }
    if (errors_.count > 0) {
        summary << QStringLiteral("执行出错而跳过的语句 %1 条：").arg(errors_.count);
        errors_.appendTo(&summary);
    }

    if (nodes.empty()) {
        summary.insert(1, QStringLiteral("命令流中没有可转换为 CGCS 的单元（支持 LINK、BEAM/PIPE、膜壳 SHELL41/63/181/281、MASS21）。"));
        if (log != nullptr) *log = summary.join(QStringLiteral("\n"));
        return false;
    }
    guiModel.replaceData(std::move(nodes),
                         std::move(lineElements),
                         std::move(loadGroups),
                         std::move(pointLoads),
                         {},
                         {},
                         std::move(constraints),
                         {},
                         {},
                         {},
                         std::move(beamElements),
                         std::move(temperatureLoads));
    if (log != nullptr) *log = summary.join(QStringLiteral("\n"));
    return true;
}

} // namespace

// ---------------------------------------------------------------------------------------------

namespace gt::io {

bool AnsysApdlFileService::loadGuiModel(const QString& filePath,
                                        gt::model::GuiModel& guiModel,
                                        QString* errorMessage,
                                        const LoadProgressCallback& progressCallback) {
    try {
        ApdlInterpreter interpreter(filePath, progressCallback);
        interpreter.runMainFile();
        if (progressCallback) {
            progressCallback(90, 100, QStringLiteral("Building model..."));
        }
        QString log;
        const bool ok = interpreter.buildModel(guiModel, &log);
        if (errorMessage != nullptr) *errorMessage = log;
        return ok;
    } catch (const ApdlError& error) {
        if (errorMessage != nullptr) *errorMessage = QStringLiteral("ANSYS 命令流导入失败：%1").arg(error.message());
    } catch (const std::exception& error) {
        if (errorMessage != nullptr) *errorMessage = QStringLiteral("ANSYS 命令流导入失败：%1").arg(QString::fromLocal8Bit(error.what()));
    }
    return false;
}

bool AnsysApdlFileService::looksLikeApdl(const QString& filePath) {
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        return false;
    }
    const QByteArray head = file.read(256 * 1024);
    QString text = QString::fromUtf8(head);
    if (text.contains(QChar::ReplacementCharacter)) text = QString::fromLocal8Bit(head);
    static const QSet<QString> strong = {
        QStringLiteral("/PREP7"), QStringLiteral("/CLEAR"), QStringLiteral("/SOLU"), QStringLiteral("/POST1"),
        QStringLiteral("ET"), QStringLiteral("KEYOPT"), QStringLiteral("SECTYPE"), QStringLiteral("SECDATA"),
        QStringLiteral("MP"), QStringLiteral("MPDATA"), QStringLiteral("NBLOCK"), QStringLiteral("EBLOCK"),
        QStringLiteral("*DIM"), QStringLiteral("*VREAD"), QStringLiteral("LMESH"), QStringLiteral("AMESH"),
        QStringLiteral("LESIZE"), QStringLiteral("NUMMRG"), QStringLiteral("INISTATE")};
    static const QSet<QString> common = {
        QStringLiteral("N"), QStringLiteral("E"), QStringLiteral("EN"), QStringLiteral("K"), QStringLiteral("L"),
        QStringLiteral("A"), QStringLiteral("R"), QStringLiteral("D"), QStringLiteral("F"), QStringLiteral("DK"),
        QStringLiteral("TYPE"), QStringLiteral("MAT"), QStringLiteral("REAL"), QStringLiteral("SECNUM"),
        QStringLiteral("LATT"), QStringLiteral("NSEL"), QStringLiteral("ESEL"), QStringLiteral("LSEL"),
        QStringLiteral("ALLSEL"), QStringLiteral("FINISH"), QStringLiteral("*DO"), QStringLiteral("*ENDDO"),
        QStringLiteral("*IF"), QStringLiteral("*ENDIF"), QStringLiteral("*GET"), QStringLiteral("SOLVE"),
        QStringLiteral("ANTYPE"), QStringLiteral("CSYS"), QStringLiteral("NGEN"), QStringLiteral("EGEN"),
        QStringLiteral("/COM"), QStringLiteral("/TITLE"), QStringLiteral("CM"), QStringLiteral("CMSEL")};
    int strongHits = 0;
    int hits = 0;
    int considered = 0;
    for (const QString& raw : physicalLines(text)) {
        const QString line = stripApdlComment(raw).trimmed();
        if (line.isEmpty()) continue;
        if (++considered > 600) break;
        const QString cmd = leadingCommand(line);
        if (strong.contains(cmd)) {
            ++strongHits;
            ++hits;
        } else if (common.contains(cmd) && (line.contains(QLatin1Char(',')) || cmd.startsWith(QLatin1Char('/')) || cmd == QStringLiteral("FINISH"))) {
            ++hits;
        } else if (indexOfTopLevel(line, QLatin1Char('=')) > 0 && isIdentifier(line.left(indexOfTopLevel(line, QLatin1Char('='))).trimmed())) {
            ++hits;
        }
    }
    return considered > 0 && hits >= 3 && (strongHits > 0 || hits * 2 >= considered);
}

bool AnsysApdlFileService::isApdlFile(const QString& filePath) {
    const QString suffix = QFileInfo(filePath).suffix().toLower();
    static const QSet<QString> definite = {QStringLiteral("mac"), QStringLiteral("apdl"), QStringLiteral("ans"),
                                           QStringLiteral("cdb"), QStringLiteral("lgw")};
    static const QSet<QString> ambiguous = {QStringLiteral("inp"), QStringLiteral("dat"), QStringLiteral("log"),
                                            QStringLiteral("txt"), QStringLiteral("cmd")};
    if (definite.contains(suffix)) return true;
    return ambiguous.contains(suffix) && looksLikeApdl(filePath);
}

} // namespace gt::io
