#include "mainwindow.h"
#include <QApplication>
#include <QIcon>
#include <QGuiApplication>
#include "experiment/ConfigManager.h"
#include "hal/ModbusRtuAdapter.h"
#include "experiment/ExperimentRunner.h"

int main(int argc, char *argv[])
{
    // PassThrough：让 Qt 使用精确缩放比（不四舍五入），避免 125% 等非整数比例下布局压缩
    QGuiApplication::setHighDpiScaleFactorRoundingPolicy(
        Qt::HighDpiScaleFactorRoundingPolicy::PassThrough);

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
    // 显式双进程fake入口；不自动启动服务、不访问总线、不改变原窗口布局。
    const auto args=a.arguments();
    const int socketArg=args.indexOf("--runtime-socket");
    if(socketArg>=0 && socketArg+1<args.size())runner.connectRuntime(args[socketArg+1]);

    return a.exec();
}
