#ifndef CONFIGURATIONPAGE_H
#define CONFIGURATIONPAGE_H
#include <QWidget>
#include <QMap>
class ConfigurationDocument;
class QComboBox;
class QLineEdit;
class QCheckBox;
class QLabel;
class QPushButton;

// 仅编辑配置副本，不直接操作规划器或电机；空值保持“未配置”，不填默认物理限值。
class ConfigurationPage : public QWidget
{
    Q_OBJECT
public:
    explicit ConfigurationPage(ConfigurationDocument *document, QWidget *parent = nullptr);
    bool hasPendingEdits() const;
    void reload();
signals:
    void pendingEditsChanged(bool pending);
    void message(const QString &text);
private slots:
    void loadAxis();
    void applyPlanning();
    void markPending();
private:
    ConfigurationDocument *m_document = nullptr;
    QComboBox *m_axes = nullptr;
    QComboBox *m_kind = nullptr;
    QComboBox *m_unit = nullptr;
    QCheckBox *m_verified = nullptr;
    QLabel *m_units = nullptr;
    QLabel *m_identity = nullptr;
    QPushButton *m_apply = nullptr;
    QMap<QString, QLineEdit *> m_numbers;
    bool m_loading = false;
    bool m_pending = false;
};
#endif // CONFIGURATIONPAGE_H
