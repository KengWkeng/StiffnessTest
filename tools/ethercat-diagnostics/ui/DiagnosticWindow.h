#ifndef DIAGNOSTICWINDOW_H
#define DIAGNOSTICWINDOW_H
#include <QMainWindow>
#include "diagnostics/RawDiagnostic.h"
class ConfigurationDocument;
class ConfigurationPage;
class DiagnosticController;
class LogWindow;
class QLabel;
class QTableWidget;
class QPushButton;
class QAction;

// 独立附加软件的主窗口；业务程序不链接此类，不创建调试dock或规划输入框。
class DiagnosticWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit DiagnosticWindow(const QString &eventLogPath, QWidget *parent = nullptr);
    ~DiagnosticWindow() override;
protected:
    void closeEvent(QCloseEvent *event) override;
private slots:
    void openConfiguration();
    void saveConfigurationAs();
    void startAcquisition();
    void updateActions();
    void showSample(const raw_diagnostic::Sample &sample);
private:
    bool confirmDiscardEdits();
    bool m_closing = false;
    ConfigurationDocument *m_document = nullptr;
    DiagnosticController *m_controller = nullptr;
    ConfigurationPage *m_configurationPage = nullptr;
    LogWindow *m_logWindow = nullptr;
    QTableWidget *m_samples = nullptr;
    QLabel *m_configurationPath = nullptr;
    QPushButton *m_start = nullptr;
    QPushButton *m_stop = nullptr;
    QAction *m_open = nullptr;
    QAction *m_saveAs = nullptr;
};
#endif // DIAGNOSTICWINDOW_H
