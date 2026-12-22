#include "task_coordination.h"

#include <Arduino.h>

TaskCoordination::Conditions TaskCoordination::conditions() {
    const auto inputs = runtime.snapshot();
    return inputs.at(millis());
}
