#ifndef WINDOWCORNERMANAGER_H
#define WINDOWCORNERMANAGER_H


#include <QObject>

class WindowCornerManager : public QObject
{
    Q_OBJECT

public:
    explicit WindowCornerManager(QObject* parent = nullptr);

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    void applySquareCorners(QWidget* window);
};


#endif // WINDOWCORNERMANAGER_H
