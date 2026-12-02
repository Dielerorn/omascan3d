#pragma once

#include <QObject>
#include <QUrl>

// Asks the user where a scan should be saved. Abstract so that tests can
// answer without a desktop.
class FilePicker : public QObject {
    Q_OBJECT

public:
    explicit FilePicker(QObject *parent = nullptr) : QObject(parent) {}
    ~FilePicker() override = default;

    virtual void exportScan(const QUrl &suggestedUrl) = 0;

signals:
    void exportSelected(const QUrl &url);
    void failed(const QString &message);
};
