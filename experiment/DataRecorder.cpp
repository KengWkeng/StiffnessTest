#include "DataRecorder.h"
#include <QCoreApplication>
#include <QDir>

DataRecorder::DataRecorder(QObject *parent) : QObject(parent) {}

DataRecorder::~DataRecorder()
{
    if (m_file.isOpen()) {
        m_stream.flush();
        m_file.close();
    }
}

bool DataRecorder::openNewFile(const QString &dir, const QString &description)
{
    closeFile();

    // 相对于程序运行目录解析路径
    QString absDir = QDir(QCoreApplication::applicationDirPath()).absoluteFilePath(dir);
    QDir d(absDir);
    if (!d.exists()) d.mkpath(".");

    QString timestamp = QDateTime::currentDateTime().toString("yyyy-MM-dd_HH-mm-ss");
    QString filename = QString("%1_%2.csv").arg(description, timestamp);
    m_currentFilePath = d.absoluteFilePath(filename);

    m_file.setFileName(m_currentFilePath);
    if (!m_file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        emit errorOccurred(QString("无法创建文件: %1").arg(m_currentFilePath));
        return false;
    }
    m_stream.setDevice(&m_file);

    // 写文件头注释
    m_stream << "# 刚度测试数据\n";
    m_stream << "# 日期: " << QDateTime::currentDateTime().toString("yyyy-MM-dd") << "\n";
    m_stream << "# 说明: " << description << "\n";

    // 初始化固定列
    m_headerColumns = {"时间", "力1", "位移1", "力2", "位移2"};
    writeHeader();

    emit fileSaved(m_currentFilePath);
    return true;
}

void DataRecorder::closeFile()
{
    if (m_file.isOpen()) {
        m_stream.flush();
        m_file.close();
    }
    m_headerColumns.clear();
}

void DataRecorder::recordSnapshot(const DataPoint &point)
{
    if (!m_file.isOpen()) return;

    // 动态扩展表头（手动模式附加字段）
    bool headerChanged = false;
    for (const auto &ef : point.extraFields) {
        if (ef.first.isEmpty()) continue;
        if (!m_headerColumns.contains(ef.first)) {
            m_headerColumns.append(ef.first);
            headerChanged = true;
        }
    }

    // 如果表头有变化，重写整个文件头
    if (headerChanged) {
        m_file.seek(0);
        m_file.resize(0);
        // 重写注释
        m_stream << "# 刚度测试数据\n";
        m_stream << "# 日期: " << QDateTime::currentDateTime().toString("yyyy-MM-dd") << "\n";
        m_stream << "# 说明: " << "\n";
        writeHeader();
    }

    // 构建数据行
    QStringList row;
    for (const auto &col : m_headerColumns) {
        if (col == "时间") {
            row.append(point.time.toString("HH:mm:ss"));
        } else if (col == "力1") {
            row.append(QString::number(point.force1));
        } else if (col == "位移1") {
            row.append(QString::number(point.disp1));
        } else if (col == "力2") {
            row.append(QString::number(point.force2));
        } else if (col == "位移2") {
            row.append(QString::number(point.disp2));
        } else {
            // 附加字段：在 extraFields 中查找
            bool found = false;
            for (const auto &ef : point.extraFields) {
                if (ef.first == col) {
                    row.append(ef.second);
                    found = true;
                    break;
                }
            }
            if (!found) row.append("");
        }
    }
    m_stream << row.join(",") << "\n";
}

void DataRecorder::flush()
{
    if (m_file.isOpen()) m_stream.flush();
}

void DataRecorder::writeHeader()
{
    m_stream << m_headerColumns.join(",") << "\n";
    m_stream.flush();
}
