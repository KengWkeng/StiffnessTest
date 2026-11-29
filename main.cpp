#include "mainwindow.h"
#include <QApplication>
#include <QIcon>
#include <QGuiApplication>
#include "experiment/ConfigManager.h"
#include "hal/ModbusRtuAdapter.h"
#include "experiment/ExperimentRunner.h"
#include "ethercat/session_log.h"
#include <cstdlib>

int main(int argc, char *argv[])
{
    QGuiApplication::setHighDpiScaleFactorRoundingPolicy(
        Qt::HighDpiScaleFactorRoundingPolicy::PassThrough);

    int rc = 0;
    {
        QApplication a(argc, argv);
        a.setApplicationName("刚度测试控制系统");
        a.setWindowIcon(QIcon(":/new/prefix1/logo.ico"));

        const char* envdir = getenv("STIFFNESS_LOG_DIR");
        session_log_start(envdir, nullptr, "stiffness-ethercat-first");
        session_log_qt_install();

        ConfigManager config;
        ModbusRtuAdapter adapter;
        ExperimentRunner runner(&config);

        MainWindow w(&config, &adapter, &runner);
        w.setWindowIcon(QIcon(":/new/prefix1/logo.ico"));
        w.show();

        rc = a.exec();
    }
    /* 窗口与 Runner 析构（释放主站）之后再关日志。 */
    session_log_close();
    return rc;
}
