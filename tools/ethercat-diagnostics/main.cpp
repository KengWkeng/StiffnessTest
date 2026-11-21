#include "ui/DiagnosticWindow.h"
#include <QApplication>
#include <QDir>
#include <QLockFile>
#include <QMessageBox>
#include <QStandardPaths>
#include <QUuid>

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    QCoreApplication::setOrganizationName(QStringLiteral("StiffnessTest"));
    QCoreApplication::setApplicationName(QStringLiteral("EthercatDiagnostics"));
    const QString directory = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
    // 仅做单实例锁；事件日志目录创建和全部落盘交给worker线程。
    const auto runtime = QStandardPaths::writableLocation(QStandardPaths::RuntimeLocation);
    QLockFile lock(QDir(runtime).filePath(QStringLiteral("stiffness-ethercat-diagnostics.lock")));
    if (!lock.tryLock(0)) {
        QMessageBox::warning(nullptr, QObject::tr("已有诊断工具"), QObject::tr("请使用已打开的附加工具，不要启动第二个实例。"));
        return 1;
    }
    const QString logPath = directory + QStringLiteral("/events-")
                            + QUuid::createUuid().toString(QUuid::WithoutBraces) + QStringLiteral(".log");
    DiagnosticWindow window(logPath);
    window.show();
    return app.exec();
}
