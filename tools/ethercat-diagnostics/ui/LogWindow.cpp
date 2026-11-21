#include "LogWindow.h"
#include <QLabel>
#include <QPlainTextEdit>
#include <QVBoxLayout>

LogWindow::LogWindow(const QString &filePath, QWidget *parent) : QDialog(parent)
{
    setWindowTitle(tr("EtherCAT诊断日志"));
    resize(850, 420);
    auto *layout = new QVBoxLayout(this);
    auto *path = new QLabel(tr("后台文件：%1").arg(filePath), this);
    path->setWordWrap(true);
    m_text = new QPlainTextEdit(this);
    m_text->setReadOnly(true);
    m_text->setMaximumBlockCount(5000); // 限制显示内存，完整记录仍保留在文件中。
    layout->addWidget(path);
    layout->addWidget(m_text);
}

void LogWindow::appendRecord(const QString &record)
{
    m_text->appendPlainText(record);
}
