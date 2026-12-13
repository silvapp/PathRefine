#pragma once

#include <QString>

class QApplication;
class QPushButton;
class QWidget;

namespace pathrefine {

void configure_appearance(QApplication& app);
void set_button_icons(QWidget& window);
QPushButton* action_button(const QString& name, const QString& text, const QString& icon,
                           const QString& tip = {});
QWidget* divider(bool vertical = false);

} // namespace pathrefine
