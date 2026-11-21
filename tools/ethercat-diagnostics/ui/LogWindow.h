#ifndef LOGWINDOW_H
#define LOGWINDOW_H
#include <QDialog>
class QPlainTextEdit;

// 日志为独立窗口，关闭只隐藏视图，不影响后台文件或采集生命周期。
class LogWindow : public QDialog
{
    Q_OBJECT
public:
    explicit LogWindow(const QString &filePath, QWidget *parent = nullptr);
public slots:
    void appendRecord(const QString &record);
private:
    QPlainTextEdit *m_text = nullptr;
};
#endif // LOGWINDOW_H
