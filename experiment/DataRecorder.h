#ifndef DATARECORDER_H
#define DATARECORDER_H

#include <QObject>
#include <QFile>
#include <QTextStream>
#include <QDateTime>
#include <QVector>

// 单次采集数据点
struct DataPoint {
    QTime time;
    double force1 = 0.0, force2 = 0.0;  // N
    double disp1 = 0.0, disp2 = 0.0;    // mm
    bool force1Valid = false, force2Valid = false;
    bool disp1Valid = false, disp2Valid = false;
    quint64 force1Seq = 0, force2Seq = 0;
    quint64 disp1Seq = 0, disp2Seq = 0;
    qint64 force1ReceiveTimeMs = 0, force2ReceiveTimeMs = 0;
    qint64 disp1ReceiveTimeMs = 0, disp2ReceiveTimeMs = 0;
    double s_mm = 0.0, b_mm = 0.0;  // 平均单侧进给与差动偏置；无效时 coordinatesValid=false
    bool coordinatesValid = false;
    QString stiffnessPhase;
    // 手动模式附加字段: {name, value}
    QVector<QPair<QString, QString>> extraFields;
};

// CSV 数据记录器，运行在 Thread 3
class DataRecorder : public QObject {
    Q_OBJECT
public:
    explicit DataRecorder(QObject *parent = nullptr);
    ~DataRecorder() override;

    // 新建实验文件（关闭旧文件，创建新文件）
    bool openNewFile(const QString &dir, const QString &description);
    void closeFile();
    bool isRecording() const { return m_file.isOpen(); }

public slots:
    void recordSnapshot(const DataPoint &point);
    void flush();

signals:
    void fileSaved(const QString &path);
    void errorOccurred(const QString &msg);

    // 新记录开始（用于UI清理和模式互斥）
    void recordingStarted(const QString &filePath);

    // 每条数据实时记录后发出（用于图表实时更新）
    void dataPointRecorded(const DataPoint &point);

private:
    void writeHeader();

    QFile m_file;
    QTextStream m_stream;
    QStringList m_headerColumns;  // 已建立的表头列名（首次采集后锁死）
    bool m_headerLocked = false;
    QString m_currentFilePath;
};

Q_DECLARE_METATYPE(DataPoint)  // 支持跨线程 queued signal/slot 传递 DataPoint

#endif // DATARECORDER_H
