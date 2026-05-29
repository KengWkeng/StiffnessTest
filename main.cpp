#include "mainwindow.h"
#include <QApplication>
#include <QIcon>
#include "experiment/ConfigManager.h"
#include "hal/ModbusRtuAdapter.h"
#include "experiment/ExperimentRunner.h"

int main(int argc, char *argv[])
{
    QApplication a(argc, argv);
    a.setApplicationName("刚度测试控制系统");
    a.setWindowIcon(QIcon(":/new/prefix1/logo.ico"));

    // 创建核心对象（不自动加载配置，不自动连接）
    ConfigManager config;
    ModbusRtuAdapter adapter;
    ExperimentRunner runner(&config);

    MainWindow w(&config, &adapter, &runner);
    w.setWindowIcon(QIcon(":/new/prefix1/logo.ico"));
    w.show();

    return a.exec();
}
