#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QChart>
#include <QScatterSeries>
#include "experiment/ExperimentRunner.h"

class ConfigManager;
class ModbusRtuAdapter;
class ExperimentRunner;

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

private slots:
    // 状态更新
    void onStateChanged(ExperimentState state);
    void onMotorStatusUpdated(int motorIndex, MotorStatus status);
    void onMotorPositionUpdated(int motorIndex, double pos_mm);
    void onLoadCellUpdated(double raw1, double raw2, double disp1, double disp2);
    void onDisplacementUpdated(int sensorIndex, qint32 value);
    void onOverloadAlarm(int channel, double rawValue);
    void onAutoProgressUpdated(int round, int total, int step, int totalSteps);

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
};

#endif // MAINWINDOW_H
