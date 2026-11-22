// 无桌面QWidget入口回归：真实菜单、快捷键、文件对话框和原按钮，不旁路调用Runner业务命令。
#include "mainwindow.h"
#include "experiment/ConfigManager.h"
#include "experiment/ExperimentRunner.h"
#include "experiment/SimulationLogWindow.h"
#include "hal/ModbusRtuAdapter.h"
#include <QAction>
#include <QApplication>
#include <QDebug>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QLabel>
#include <QLineEdit>
#include <QFileInfo>
#include <QUuid>
#include <QProcess>
#include <QTemporaryDir>
#include <QMenu>
#include <QMenuBar>
#include <QPushButton>
#include <QTest>
#include <QTimer>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)
static void message(QtMsgType type, const QMessageLogContext &, const QString &text)
{
    const bool knownOffscreen = text.startsWith("This plugin does not support propagateSizeHints()") ||
        text.startsWith("This plugin does not support raise()") ||
        text.startsWith("This plugin does not support grabbing the keyboard");
    std::fprintf(stderr,"%s%s\n",knownOffscreen ? "KNOWN_OFFSCREEN: " : "",text.toUtf8().constData());
    if (type==QtFatalMsg || type==QtCriticalMsg || (type==QtWarningMsg && !knownOffscreen)) std::abort();
}
static bool until(const std::function<bool()> &ready,int timeout=4000)
{
    QElapsedTimer clock;clock.start();
    while (!ready() && clock.elapsed()<timeout) QTest::qWait(5);
    return ready();
}
static QRect inWindow(QWidget *widget, QWidget *window)
{
    return QRect(widget->mapTo(window,QPoint(0,0)),widget->size());
}
int main(int argc,char **argv)
{
    CHECK(argc==3 || argc==5);
    const bool remote = argc==5;
    const QString evidence=QString::fromLocal8Bit(argv[2]);
    CHECK(QDir().mkpath(evidence+"/runtime"));
    CHECK(QFile::setPermissions(evidence+"/runtime",QFile::ReadOwner|QFile::WriteOwner|QFile::ExeOwner));
    qputenv("XDG_RUNTIME_DIR",(evidence+"/runtime").toUtf8());
    qputenv("XDG_DATA_HOME",(evidence+"/data").toUtf8());
    qputenv("XDG_CONFIG_HOME",(evidence+"/config-"+QUuid::createUuid().toString(QUuid::WithoutBraces)).toUtf8());
    QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    qInstallMessageHandler(message);
    QApplication app(argc,argv);app.setApplicationName("mainwindow-entry-regression");
    ConfigManager config;ModbusRtuAdapter adapter;ExperimentRunner runner(&config);
    bool logReady=false;double reference=0;int updates=0;
    QObject::connect(&runner,&ExperimentRunner::errorOccurred,[](const QString &line){qInfo()<<"UI_ERROR"<<line;});
    QObject::connect(&runner,&ExperimentRunner::simulationEvent,[&](const QString &line){if(line.contains("已连接"))logReady=true;});
    QObject::connect(&runner,&ExperimentRunner::simulationReferenceUpdated,[&](int,double q,const QString &){reference=q;++updates;});
    QTemporaryDir serviceDir;
    QProcess service;
    if(remote) {
        CHECK(serviceDir.isValid());
        CHECK(QFile::setPermissions(serviceDir.path(),QFile::ReadOwner|QFile::WriteOwner|QFile::ExeOwner));
        const QString socket = serviceDir.filePath("runtime.sock");
        service.start(QString::fromLocal8Bit(argv[3]), {"--fake",QString::fromLocal8Bit(argv[4]),"--socket",socket});
        CHECK(service.waitForStarted());
        CHECK(until([&]{return QFile::exists(socket);}));
        CHECK(runner.connectRuntime(socket));
        QTest::qWait(150); // 仅建立IPC；配置连接仍须由原菜单触发。
    }
    MainWindow window(&config,&adapter,&runner);
    window.showNormal();window.resize(1280,800);window.activateWindow();QTest::qWait(50);
    const QRect viewport(0,0,1280,800);
    auto *bar=window.menuBar();auto *menu=window.findChild<QMenu*>("applicationFileMenu");
    auto *open=window.findChild<QAction*>("actionLoadConfiguration");
    auto *connect=window.findChild<QAction*>("actionConnectConfiguration");
    auto *log=window.findChild<QAction*>("actionSimulationLog");
    CHECK(menu && open && connect && log && bar->isVisible() && !bar->isNativeMenuBar());
    CHECK(open->shortcut()==QKeySequence(Qt::CTRL|Qt::Key_O));
    CHECK(connect->shortcut()==QKeySequence(Qt::CTRL|Qt::Key_K));
    CHECK(log->shortcut()==QKeySequence(Qt::CTRL|Qt::Key_L));
    CHECK(menu->title().contains("&F"));
    const QRect fileRect=bar->actionGeometry(menu->menuAction());
    CHECK(viewport.contains(QRect(bar->mapTo(&window,fileRect.topLeft()),fileRect.size())));
    qInfo()<<"window"<<window.size()<<"minimum"<<window.minimumSize()<<"minimumHint"<<window.minimumSizeHint();
    qInfo()<<"visible File menu"<<fileRect;
    for(const auto *name:{"loadConfigButton","connectButton","moveM1Btn","prepEmergencyBtn"}) {
        auto *button=window.findChild<QPushButton*>(name);CHECK(button);
        qInfo()<<name<<"visible"<<button->isVisible()<<"rectInWindow"<<inWindow(button,&window);
    }
    // 实际鼠标打开菜单，确认条目在1280x800视口内可达。
    QTest::mouseClick(bar,Qt::LeftButton,Qt::NoModifier,fileRect.center());
    CHECK(until([&]{return menu->isVisible();}));
    for(auto *action:{open,connect,log}) {
        const auto rect=menu->actionGeometry(action);
        CHECK(!rect.isEmpty() && action->isEnabled());
        CHECK(viewport.contains(QRect(window.mapFromGlobal(menu->mapToGlobal(rect.topLeft())),rect.size())));
    }
    QTest::keyClick(menu,Qt::Key_Escape);CHECK(!menu->isVisible());
    // Ctrl+O必须真正弹出原onLoadConfig的对话框，再由该对话框加载模拟JSON。
    bool selected=false, dialogConnected=false;QTimer selectFile;selectFile.setInterval(20);
    QObject::connect(&selectFile,&QTimer::timeout,[&]{
        auto *dialog=qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
        if(!dialog)return;
        if(!dialogConnected) {
            dialogConnected=true;
            QObject::connect(dialog,&QDialog::accepted,[&]{selected=true;selectFile.stop();});
        }
        // QFileSystemModel异步加载目录；保留重试直至对话框实际accepted，不能“发现对话框”就假成功。
        const auto profile=QString::fromLocal8Bit(argv[1]);
        CHECK(QFileInfo::exists(profile));
        dialog->selectFile(profile);
        // 与用户在文件名栏输入完整路径等价，不依赖异步目录树的选择状态。
        auto *name=dialog->findChild<QLineEdit*>("fileNameEdit");CHECK(name);
        name->setText(profile);
        qInfo()<<"FILE_DIALOG_SELECTION"<<dialog->selectedFiles();
        CHECK(QMetaObject::invokeMethod(dialog,"accept",Qt::QueuedConnection));
    });
    selectFile.start();
    QTimer::singleShot(3000,&window,[&]{CHECK(selected);});
    QTest::keyClick(&window,Qt::Key_O,Qt::ControlModifier);
    CHECK(selected && config.isEthercatProfile());
    CHECK(config.hardwareInventory().document.value("profileName").toString().contains("TEST_SIMULATION"));
    CHECK(window.findChild<QAction*>("actionProfileMode")->text().contains("TEST_SIMULATION"));
    CHECK(!runner.guiSimulationEnabled()); // 加载配置不自动连接。
    // 离屏QPA没有桌面窗口管理器；对话框关闭后显式等待焦点回到主窗再发送键盘事件。
    window.activateWindow();CHECK(QTest::qWaitForWindowActive(&window));
    QObject::connect(connect,&QAction::triggered,[]{qInfo()<<"CONNECT_ACTION_TRIGGERED";});
    QTest::keyClick(&window,Qt::Key_K,Qt::ControlModifier);
    CHECK(until([&]{return logReady;}));
    CHECK(runner.guiSimulationEnabled());
    auto *target=window.findChild<QDoubleSpinBox*>("m1TargetSpinBox");
    auto *move=window.findChild<QPushButton*>("moveM1Btn");
    auto *stop=window.findChild<QPushButton*>("prepEmergencyBtn");
    CHECK(viewport.contains(inWindow(move,&window)) && viewport.contains(inWindow(stop,&window)));
    updates=0;target->setValue(.5);QTest::mouseClick(move,Qt::LeftButton);
    CHECK(until([&]{return runner.guiSimulationBusy();}) && runner.lastSimulationResult().simulatedEndpointsMm.isEmpty());
    CHECK(until([&]{return updates>=5 && reference>0;}));CHECK(reference>0 && reference<=.5);
    CHECK(until([&]{return !runner.guiSimulationBusy();}));
    CHECK((remote || runner.lastSimulationResult().state==motion::CommandState::Completed) && std::abs(reference-.5)<1e-9);
    CHECK(window.findChild<QLabel*>("motor1PosLabel")->text().contains("模拟参考"));
    QTest::keyClick(&window,Qt::Key_L,Qt::ControlModifier);
    SimulationLogWindow *logWindow=nullptr;
    for(auto *dialog:window.findChildren<QDialog*>())
        if(auto *candidate=dynamic_cast<SimulationLogWindow*>(dialog))logWindow=candidate;
    CHECK(logWindow && logWindow->isVisible());logWindow->close();
    CHECK(!logWindow->isVisible());
    updates=0;target->setValue(2);QTest::mouseClick(move,Qt::LeftButton);
    CHECK(until([&]{return updates>=5;}));
    QTest::mouseClick(stop,Qt::LeftButton);
    if(remote) {
        CHECK(until([&]{return !runner.guiSimulationBusy();}));
        CHECK(reference<2); // fake减速而非原本地计时器冻结位置。
    } else {
        CHECK(until([&]{return runner.lastSimulationResult().state==motion::CommandState::Stopping;}));
        const double frozen=reference;QTest::qWait(50);
        CHECK(reference==frozen);
    }
    CHECK(runner.lastSimulationResult().simulatedEndpointsMm.isEmpty());
    CHECK(!runner.lastSimulationResult().hardwareFeedbackValid);
    QFile file(runner.simulationLogPath());CHECK(file.open(QIODevice::ReadOnly));
    CHECK(file.readAll().contains(remote ? "FAKE" : "逐拍输出参考"));
    qInfo()<<"PASS visible menu / Ctrl+O -> actual file dialog -> Ctrl+K -> original M1 / stop buttons / Ctrl+L";
    qInfo()<<"MAIN_LOG"<<runner.simulationLogPath();
    runner.displacementUpdated(0,std::numeric_limits<double>::quiet_NaN());
    CHECK(window.findChild<QLabel*>("disp1ValueLabel")->text().contains("无效"));
    runner.displacementUpdated(0,.1234);
    CHECK(window.findChild<QLabel*>("disp1ValueLabel")->text().contains("0.123"));
    window.close();
    if(remote){service.terminate();CHECK(service.waitForFinished(4000));CHECK(service.exitCode()==0);}
    return 0;
}
