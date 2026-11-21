#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QChart>
#include <QScatterSeries>
#include <QMap>
#include "experiment/ExperimentRunner.h"

// 前向声明（仅指针使用，避免在头文件中拉入完整 QLabel 定义）
class QLabel;
class QCheckBox;
class QDoubleSpinBox;
class QSpinBox;
class QPushButton;
class QGroupBox;

class ConfigManager;
class ModbusRtuAdapter;
class ExperimentRunner;

struct DataPoint;  // 来自 DataRecorder，用于信号槽声明

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(ConfigManager *config, ModbusRtuAdapter *adapter,
                        ExperimentRunner *runner, QWidget *parent = nullptr);
    ~MainWindow() override;

protected:
    void closeEvent(QCloseEvent *event) override;
    bool eventFilter(QObject *obj, QEvent *event) override;

private slots:
    // 状态更新
    void onStateChanged(ExperimentState state);
    void onMotorStatusUpdated(int motorIndex, MotorStatus status);
    void onMotorPositionUpdated(int motorIndex, double pos_mm);
    void onLoadCellUpdated(double raw1, double raw2, double disp1, double disp2);
    void onDisplacementUpdated(int sensorIndex, double value_mm);
    void onOverloadAlarm(int channel, double rawValue);
    void onAutoProgressUpdated(int round, int total, int step, int totalSteps);

    // 设备离线/恢复
    void onDeviceOffline(const QString &deviceName, quint8 slaveId);
    void onDeviceOnline(const QString &deviceName, quint8 slaveId);
    void onAllDevicesOnlineChanged(bool allOnline);
    void onStiffnessStatusUpdated();
    void onStartForceBalance();
    void onStartSynchronousLoading();
    void onSoftwareStop();

    // 数据记录与图表
    void onRecordingStarted(const QString &filePath);
    void onDataPointRecorded(const DataPoint &point);

    // 手动加载/连接
    void onLoadConfig();
    void onConnectDevice();

private:
    void setupUiConnections();
    void applyModeGuard();
    void updateInputLimits();
    void updateAutoTestLabels();
    void clearCharts();
    void lockExtraInfoTable();
    void unlockExtraInfoTable();
    void saveTableHeader();
    void loadTableHeader();

    // 创建并布局电机状态位指示灯（每bit一个彩色”灯”）
    void setupMotorStatusLights();
    void setupStiffnessControls();
    void refreshStiffnessControls();
    void setSystemStatusLed(int index, bool on, const QString &onColor);
    void updateManualZeroWarning();  // 手动模式零点保护提示显示/隐藏
    void updateMotorLabel(int motorIndex);  // 更新电机标签显示（包含位置、状态、速度）
    void showOfflinePopup();         // 合并弹窗（去抖）
    void showInlineError(const QString &key, const QString &msg);
    void clearInlineError(const QString &key = QString());
    void refreshErrorLabel();

    // 图表坐标轴动态更新（带10%边界）
    void updateChartRanges();

    Ui::MainWindow *ui;
    ConfigManager *m_config;
    ModbusRtuAdapter *m_adapter;
    ExperimentRunner *m_runner;

    // QChart 散点图
    QScatterSeries *m_f1d1Series = nullptr;
    QScatterSeries *m_f2d2Series = nullptr;
    QChart *m_chart1 = nullptr;
    QChart *m_chart2 = nullptr;

    bool m_connected = false;
    bool m_extraTableLocked = false;

    int m_lastValidTabIndex = 0;  // 用于页面锁定保护
    int m_dataPointCount = 0;     // 当前记录的数据点数量（用于UI显示）

    // 电机状态位指示灯（方框样式，每电机7个bit）
    // 顺序与 MotorStatus 位定义一致：
    // 0:到位, 1:回零完成, 2:运行中, 3:故障, 4:使能, 5:正软限位, 6:负软限位
    QLabel *m_motorStatusLeds[2][7] {};

    // 系统状态指示灯：0=通信, 1=报警
    QLabel *m_systemStatusLeds[2] {};
    QLabel *m_errorLabel = nullptr;

    // 手动模式保护提示（位置不为0时显示）
    QLabel *m_manualNotAtZeroWarningLabel = nullptr;

    // 电机故障追踪（bit3，任一电机故障 → 系统报警灯亮）
    bool m_motorFault[2] = {false, false};

    // logo 图片自适应
    QLabel *m_logoLabel = nullptr;
    QPixmap m_logoOrigPix;
    double m_logoAspect = 1.0;
    bool m_logoResizeGuard = false;

    // 离线设备追踪 + 弹出窗口去抖
    QSet<QString> m_offlineDeviceNames;
    QTimer *m_offlinePopupTimer = nullptr;
    bool m_offlinePopupVisible = false;
    QMap<QString, QString> m_inlineErrors; // key → 消息，同key覆盖，不同key并存

    // 两阶段加载控件（经 ExperimentRunner → MotionClient / StiffnessFacade）
    QGroupBox *m_stiffnessGroup = nullptr;
    QCheckBox *m_critContactChk = nullptr;
    QCheckBox *m_critForceDiffChk = nullptr;
    QCheckBox *m_critVelSettleChk = nullptr;
    QCheckBox *m_critWindowChk = nullptr;
    QCheckBox *m_critTimeoutChk = nullptr;
    QCheckBox *m_loadingIncChk = nullptr;
    QDoubleSpinBox *m_critContactSpin = nullptr;
    QDoubleSpinBox *m_critForceDiffSpin = nullptr;
    QDoubleSpinBox *m_critVelSettleSpin = nullptr;
    QSpinBox *m_critWindowSpin = nullptr;
    QSpinBox *m_critTimeoutSpin = nullptr;
    QDoubleSpinBox *m_loadingIncSpin = nullptr;
    QLabel *m_stiffnessPhaseLabel = nullptr;
    QLabel *m_stiffnessCoordLabel = nullptr;
    QLabel *m_stiffnessQualityLabel = nullptr;
    QPushButton *m_startBalanceBtn = nullptr;
    QPushButton *m_startPhaseBBtn = nullptr;
    QPushButton *m_softwareStopBtn = nullptr;
};


#endif // MAINWINDOW_H
