#include "DataRecorder.h"
#include <QCoreApplication>
#include <QDir>

DataRecorder::DataRecorder(QObject *parent) : QObject(parent)
{
    // 值成员也参与QObject归属，随记录器一起移入写盘线程。
    m_file.setParent(this);
}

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

    // 初始化固定列（表头在首次采集时写入）
    m_headerColumns = {"时间", "F1(N)", "D1(mm)", "F2(N)", "D2(mm)"};
    m_headerLocked = false;

    emit fileSaved(m_currentFilePath);
    emit recordingStarted(m_currentFilePath);
    return true;
}

void DataRecorder::closeFile()
{
    if (m_file.isOpen()) {
        m_stream.flush();
        m_file.close();
    }
    m_headerColumns.clear();
    m_headerLocked = false;
}

void DataRecorder::recordSnapshot(const DataPoint &point)
{
    if (!m_file.isOpen()) return;

    // 首次采集：锁死表头（固定列 + 附加字段名），写入 CSV 表头行
    if (!m_headerLocked) {
        for (const auto &ef : point.extraFields) {
            if (!ef.first.isEmpty() && !m_headerColumns.contains(ef.first))
                m_headerColumns.append(ef.first);
        }
        writeHeader();
        m_headerLocked = true;
    }

    // 构建数据行（按锁死的列顺序）
    QStringList row;
    for (const auto &col : m_headerColumns) {
        if (col == "时间") {
            row.append(point.time.toString("HH:mm:ss"));
        } else if (col == "F1(N)") {
            row.append(QString::number(point.force1, 'f', 3));
        } else if (col == "D1(mm)") {
            row.append(QString::number(point.disp1, 'f', 3));
        } else if (col == "F2(N)") {
            row.append(QString::number(point.force2, 'f', 3));
        } else if (col == "D2(mm)") {
            row.append(QString::number(point.disp2, 'f', 3));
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
    m_stream.flush();   // QTextStream 缓冲 → QFile
    m_file.flush();     // QFile → OS，确保意外崩溃后数据仍存在

    emit dataPointRecorded(point);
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


#include <QDir>
#include <QFileInfo>
void DataRecorder::openSimulationLog(const QString &path) {
    delete m_simulationLog;m_simulationLog=new QFile(path,this);
    const bool ready=QDir().mkpath(QFileInfo(path).absolutePath()) && m_simulationLog->open(QIODevice::WriteOnly|QIODevice::NewOnly);
    emit simulationLogOpened(ready);
}
void DataRecorder::appendSimulationEvent(const QString &line) {
    const auto data=(line+"\n").toUtf8();
    if(!m_simulationLog || !m_simulationLog->isOpen() || m_simulationLog->write(data)!=data.size() || !m_simulationLog->flush()) {
        emit simulationLogOpened(false);return;
    }
    emit simulationEventWritten(line);
}
