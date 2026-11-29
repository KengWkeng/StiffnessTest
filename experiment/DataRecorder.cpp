#include "DataRecorder.h"
#include "ethercat/axis_units.h"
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
    m_stream << "# F 列为校准力 y（牛顿 N）。10 mA=0 N，20 mA=500 kg×9.8=4900 N；原始列为电流 mA。\n";

    // 初始化固定列（表头在首次采集时写入）
    m_headerColumns = {"时间", "F1(N)", "D1(mm)", "F2(N)", "D2(mm)",
                       "F1_raw", "F1_x", "F1_y", "F2_raw", "F2_x", "F2_y"};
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
            row.append(QString::number(point.force1, 'f', force_calib_csv_decimals()));
        } else if (col == "D1(mm)") {
            row.append(QString::number(point.disp1, 'f', displacement_display_decimals()));
        } else if (col == "F2(N)") {
            row.append(QString::number(point.force2, 'f', force_calib_csv_decimals()));
        } else if (col == "D2(mm)") {
            row.append(QString::number(point.disp2, 'f', displacement_display_decimals()));
        } else if (col == "F1_raw") {
            row.append(QString::number(point.f1_raw, 'f', force_raw_display_decimals()));
        } else if (col == "F1_x") {
            row.append(QString::number(point.f1_x, 'f', force_calib_csv_decimals()));
        } else if (col == "F1_y") {
            row.append(QString::number(point.f1_y, 'f', force_calib_csv_decimals()));
        } else if (col == "F2_raw") {
            row.append(QString::number(point.f2_raw, 'f', force_raw_display_decimals()));
        } else if (col == "F2_x") {
            row.append(QString::number(point.f2_x, 'f', force_calib_csv_decimals()));
        } else if (col == "F2_y") {
            row.append(QString::number(point.f2_y, 'f', force_calib_csv_decimals()));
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
