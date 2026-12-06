#pragma once

// The commands that need no display: `omascan3d info`, `record`, `process`.

#include <QStringList>

namespace cli {

// True when the first argument names one of the headless commands.
bool handles(const QStringList &arguments);
// Runs it and returns the process exit code.
int run(const QStringList &arguments);

}  // namespace cli
