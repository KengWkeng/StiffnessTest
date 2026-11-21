#include "ConfigurationPage.h"
#include "config/ConfigurationDocument.h"
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleValidator>
#include <QFormLayout>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QLocale>
#include <QVBoxLayout>
#include <cmath>

ConfigurationPage::ConfigurationPage(ConfigurationDocument *document, QWidget *parent)
    : QWidget(parent), m_document(document)
{
    auto *layout = new QVBoxLayout(this);
    m_identity = new QLabel(this);
    m_identity->setWordWrap(true);
    layout->addWidget(m_identity);
    auto *form = new QFormLayout;
    m_axes = new QComboBox(this);
    m_kind = new QComboBox(this);
    m_unit = new QComboBox(this);
    m_kind->addItem(tr("未配置"), QString());
    m_kind->addItem(tr("梯形规划"), QStringLiteral("trapezoid"));
    m_kind->addItem(tr("S曲线（起止速度及加速度均为零）"), QStringLiteral("s_curve"));
    m_unit->addItem(tr("未配置"), QString());
    m_unit->addItem(tr("毫米 mm"), QStringLiteral("mm"));
    m_unit->addItem(tr("编码器计数 encoder_count"), QStringLiteral("encoder_count"));
    form->addRow(tr("配置轴"), m_axes);
    form->addRow(tr("规划算法"), m_kind);
    form->addRow(tr("坐标单位"), m_unit);
    const QList<QPair<QString, QString>> fields = {
        {"vmax", tr("最大速度")}, {"amax", tr("最大加速度")},
        {"jmax", tr("最大加加速度（S曲线必填）")},
        {"positionMin", tr("独立机械下限")}, {"positionMax", tr("独立机械上限")}};
    for (const auto &field : fields) {
        auto *edit = new QLineEdit(this);
        edit->setPlaceholderText(tr("未配置（保存为null）"));
        auto *validator = new QDoubleValidator(edit);
        validator->setLocale(QLocale::c());
        edit->setValidator(validator);
        m_numbers.insert(field.first, edit);
        form->addRow(field.second, edit);
        connect(edit, &QLineEdit::textEdited, this, &ConfigurationPage::markPending);
    }
    m_units = new QLabel(this);
    m_units->setWordWrap(true);
    form->addRow(m_units);
    m_verified = new QCheckBox(tr("机械限值已经人工核验（不等于轴或运动就绪）"), this);
    form->addRow(m_verified);
    layout->addLayout(form);
    m_apply = new QPushButton(tr("应用到配置副本"), this);
    layout->addWidget(m_apply);
    layout->addStretch();
    connect(m_axes, &QComboBox::currentIndexChanged, this, &ConfigurationPage::loadAxis);
    connect(m_kind, &QComboBox::currentIndexChanged, this, &ConfigurationPage::markPending);
    connect(m_unit, &QComboBox::currentIndexChanged, this, &ConfigurationPage::markPending);
    connect(m_verified, &QCheckBox::toggled, this, &ConfigurationPage::markPending);
    connect(m_apply, &QPushButton::clicked, this, &ConfigurationPage::applyPlanning);
    connect(document, &ConfigurationDocument::lockChanged, this, [this](bool locked) {
        setEnabled(!locked);
    });
    reload();
}

bool ConfigurationPage::hasPendingEdits() const { return m_pending; }

void ConfigurationPage::reload()
{
    m_loading = true;
    m_axes->clear();
    const auto root = m_document->inventory().document;
    for (const auto &value : root.value("axes").toArray())
        m_axes->addItem(value.toObject().value("id").toString());
    QStringList devices;
    for (const auto &value : root.value("ethercat").toObject().value("devices").toArray()) {
        const auto device = value.toObject();
        const auto match = device.value("match").toObject();
        devices.append(tr("%1：位置%2，厂商%3，产品%4")
            .arg(device.value("id").toString())
            .arg(match.value("position").isNull() ? tr("待确认") : QString::number(match.value("position").toInt()))
            .arg(match.value("vendorId").toString(), match.value("productCode").toString()));
    }
    m_identity->setText(devices.isEmpty() ? tr("未加载配置。设备身份与接线事实只读。")
                                        : devices.join(QLatin1Char('\n')));
    m_loading = false;
    loadAxis();
}

void ConfigurationPage::loadAxis()
{
    if (m_loading)
        return;
    m_loading = true;
    QJsonObject planning;
    for (const auto &value : m_document->inventory().document.value("axes").toArray()) {
        const auto axis = value.toObject();
        if (axis.value("id").toString() == m_axes->currentText())
            planning = axis.value("planning").toObject();
    }
    m_kind->setCurrentIndex(qMax(0, m_kind->findData(planning.value("kind").toString())));
    m_unit->setCurrentIndex(qMax(0, m_unit->findData(planning.value("coordinateUnit").toString())));
    for (auto it = m_numbers.cbegin(); it != m_numbers.cend(); ++it) {
        const auto value = planning.value(it.key());
        it.value()->setText(value.isDouble() ? QString::number(value.toDouble(), 'g', 17) : QString());
    }
    m_verified->setChecked(planning.value("limitsVerified").toBool());
    m_pending = false;
    m_loading = false;
    emit pendingEditsChanged(false);
    m_axes->setEnabled(true);
    m_apply->setEnabled(m_document->isLoaded() &&
                        m_document->inventory().document.value("schemaVersion").toInt() == 2);
    m_units->setText(tr("速度、加速度、加加速度分别使用坐标单位/s、/s²、/s³。"
                       "未核验机械换算不执行毫米规划；本页不生成或发送运动目标。"));
}

void ConfigurationPage::markPending()
{
    if (m_loading)
        return;
    m_pending = true;
    m_axes->setEnabled(false); // 应用前不切轴，避免输入落到另一轴。
    emit pendingEditsChanged(true);
}

void ConfigurationPage::applyPlanning()
{
    QJsonObject planning;
    const auto kind = m_kind->currentData().toString();
    const auto unit = m_unit->currentData().toString();
    planning["kind"] = kind.isEmpty() ? QJsonValue(QJsonValue::Null) : QJsonValue(kind);
    planning["coordinateUnit"] = unit.isEmpty() ? QJsonValue(QJsonValue::Null) : QJsonValue(unit);
    planning["limitsVerified"] = m_verified->isChecked();
    for (auto it = m_numbers.cbegin(); it != m_numbers.cend(); ++it) {
        const QString text = it.value()->text().trimmed();
        if (text.isEmpty()) {
            planning[it.key()] = QJsonValue::Null;
            continue;
        }
        bool ok = false;
        const double number = QLocale::c().toDouble(text, &ok);
        if (!ok || !std::isfinite(number)) {
            emit message(tr("%1不是有限数值，配置未修改。").arg(it.key()));
            return;
        }
        planning[it.key()] = number;
    }
    QString error;
    if (!m_document->setPlanning(m_axes->currentText(), planning, error)) {
        emit message(error);
        return;
    }
    m_pending = false;
    m_axes->setEnabled(true);
    emit pendingEditsChanged(false);
    emit message(tr("规划配置已校验并应用到内存副本；请另存后加载使用。未知项仍将拒绝规划。"));
}
