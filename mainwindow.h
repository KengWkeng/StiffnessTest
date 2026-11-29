#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <cstdint>
#include <QChart>
#include <QScatterSeries>
#include <QMap>
#include <QList>
#include "experiment/ExperimentRunner.h"

// 前向声明（仅指针使用，避免在头文件中拉入完整 QLabel 定义）
class QLabel;
class QPushButton;
class QDoubleSpinBox;
class QSpinBox;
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
    void onMotorRawEncoderUpdated(int motorIndex, int32_t counts, bool valid);
    void onLoadCellUpdated(double raw1, double raw2, double disp1, double disp2);
    void onDisplacementUpdated(int sensorIndex, double value_mm);
    void onOverloadAlarm(int channel, double rawValue);
    void onAutoProgressUpdated(int round, int total, int step, int totalSteps);

    // 设备离线/恢复
    void onDeviceOffline(const QString &deviceName, quint8 slaveId);
    void onDeviceOnline(const QString &deviceName, quint8 slaveId);
    void onAllDevicesOnlineChanged(bool allOnline);

    // 数据记录与图表
    void onRecordingStarted(const QString &filePath);
    void onDataPointRecorded(const DataPoint &point);

    // 手动加载/连接
    void onLoadConfig();
    void onConnectDevice();
    void onDisconnectBus();
    void onRequestEnable();
    void onRequestDisable();
    void onBusReady();
    void onBusFailed(const QString &msg);
    void onBusDisconnected();

private:
    void setupUiConnections();
    void insertCommandButtons();
    void setBusUi(const QString &text, bool connected, bool busy);
    void refreshBusControls();
    void resetStatusLights();
    void addEnableButtonsToZeroRow(QPushButton *zeroBtn, const QString &enableName, const QString &disableName, const QString &clearName);
    void applyModeGuard();
    void applyEmergencyButtonLook(QPushButton *btn);
    void applyManualMoveLock();
    void updateInputLimits();
    void applySpinBoxUserRange(QDoubleSpinBox *box, double lo, double hi, const QString &unitSuffix, int decimals);
    bool ethercatAxisUserRange(int axisIndex, double *lo, double *hi) const;
    void applyEthercatUnits();
    void updateAutoTestLabels();
    void setupAutoParamPanel();
    void onConfirmAutoTestParams();
    void refreshAutoParamEditability();
    void setupUniformButtonSizes();
    void unifyButtonGroup(const QList<QPushButton*> &buttons, int minHeight, bool equalMinWidth);
    void clearCharts();
    void lockExtraInfoTable();
    void unlockExtraInfoTable();
    void saveTableHeader();
    void loadTableHeader();

    // 创建并布局电机状态位指示灯（每bit一个彩色”灯”）
    void setupMotorStatusLights();
    void setupLinearAxisPane();
    void compactLeftLayout();
    void refreshLinearPane();
    void applyLinearUnits();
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
    QPushButton *m_disconnectButton = nullptr; /* 不再作为主入口，连接按钮兼断开/取消 */
    QList<QPushButton*> m_enableAllButtons;
    QList<QPushButton*> m_disableAllButtons;
    QList<QPushButton*> m_clearQsButtons;
    QLabel *m_motorTitleLabels[3] {};
    QString m_posUnitSuffix = " mm";
    int m_posDecimals = 4;
    QDoubleSpinBox *m_autoEndPosSpin = nullptr;
    QDoubleSpinBox *m_autoStepSpin = nullptr;
    QSpinBox *m_autoRoundsSpin = nullptr;
    QSpinBox *m_autoDwellSpin = nullptr;
    QPushButton *m_autoConfirmBtn = nullptr;
    QGroupBox *m_autoParamInputGroup = nullptr;
    QGroupBox *m_autoParamActiveGroup = nullptr;
    QLabel *m_encoderLabels[2] {};
    bool m_extraTableLocked = false;

    int m_lastValidTabIndex = 0;  // 用于页面锁定保护
    int m_dataPointCount = 0;     // 当前记录的数据点数量（用于UI显示）

    // 电机状态位指示灯（方框样式，每电机7个bit）
    // 0:到位 1:驱动快停 2:运行中 3:故障 4:使能 5:已接通 6:软件快停锁存
    QLabel *m_motorStatusLeds[3][7] {};

    // 系统状态指示灯：0=通信, 1=报警
    QLabel *m_systemStatusLeds[2] {};
    QLabel *m_errorLabel = nullptr;

    // 手动模式保护提示（位置不为0时显示）
    QLabel *m_manualNotAtZeroWarningLabel = nullptr;

    // 电机故障追踪（bit3，任一电机故障 → 系统报警灯亮）
    bool m_motorFault[3] = {false, false, false};

    // logo 图片自适应
    QLabel *m_logoLabel = nullptr;
    QWidget *m_linearPane = nullptr;
    QLabel *m_linearPosLabel = nullptr;
    QLabel *m_linearRawLabel = nullptr;
    QDoubleSpinBox *m_linearTargetSpin = nullptr;
    QPushButton *m_linearMoveBtn = nullptr;
    QPushButton *m_linearJogFwdBtn = nullptr;
    QPushButton *m_linearJogRevBtn = nullptr;
    QPushButton *m_linearEnableBtn = nullptr;
    QPushButton *m_linearDisableBtn = nullptr;
    QPushButton *m_linearZeroBtn = nullptr;
    QString m_linearUnitSuffix = QStringLiteral(" counts");
    int m_linearDecimals = 0;
    bool m_linearEnabled = false;
    bool m_linearAllowMotion = false;
    QPixmap m_logoOrigPix;
    double m_logoAspect = 1.0;
    bool m_logoResizeGuard = false;

    // 离线设备追踪 + 弹出窗口去抖
    QSet<QString> m_offlineDeviceNames;
    QTimer *m_offlinePopupTimer = nullptr;
    bool m_offlinePopupVisible = false;
    QMap<QString, QString> m_inlineErrors; // key → 消息，同key覆盖，不同key并存
};

#endif // MAINWINDOW_H
