
#include "WindowCornerManager.h"

#include <QEvent>
#include <QWidget>

#ifdef Q_OS_WIN
#include <windows.h>
#include <dwmapi.h>
#endif

WindowCornerManager::WindowCornerManager(QObject* parent)
    : QObject(parent)
{
}

bool WindowCornerManager::eventFilter(
    QObject* watched,
    QEvent* event)
{
#ifdef Q_OS_WIN

    if (event->type() == QEvent::Show ||
        event->type() == QEvent::WinIdChange)
    {
        QWidget* widget = qobject_cast<QWidget*>(watched);

        if (widget && widget->isWindow())
        {
            applySquareCorners(widget);
        }
    }

#endif

    return QObject::eventFilter(watched, event);
}

void WindowCornerManager::applySquareCorners(QWidget* window)
{
#ifdef Q_OS_WIN

    HWND hwnd = reinterpret_cast<HWND>(window->winId());

    const DWM_WINDOW_CORNER_PREFERENCE preference =
        DWMWCP_DONOTROUND;

    DwmSetWindowAttribute(
        hwnd,
        DWMWA_WINDOW_CORNER_PREFERENCE,
        &preference,
        sizeof(preference)
        );

#endif
}
