#include "SimulationLogWindow.h"
#include <QLabel>
#include <QPlainTextEdit>
#include <QVBoxLayout>
SimulationLogWindow::SimulationLogWindow(QWidget *parent):QDialog(parent) {
    setWindowTitle("离线模拟 TEST_SIMULATION — 后台事件日志");resize(950,450);
    auto *layout=new QVBoxLayout(this);
    m_path=new QLabel("连接模拟profile后生成独立日志文件",this);m_path->setWordWrap(true);
    m_path->setTextInteractionFlags(Qt::TextSelectableByMouse);layout->addWidget(m_path);
    m_text=new QPlainTextEdit(this);m_text->setReadOnly(true);m_text->setMaximumBlockCount(5000);layout->addWidget(m_text);
}
void SimulationLogWindow::append(const QString &line){m_text->appendPlainText(line);}
void SimulationLogWindow::setPath(const QString &path){m_path->setText(path);}
