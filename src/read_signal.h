#pragma once

namespace aircannect {

// A single consumer arms after an empty read. The producer notifies after
// publishing data or EOF. A notification never runs the consumer inline.
class ReadSignal {
public:
    virtual ~ReadSignal() = default;
    virtual void arm() = 0;
    virtual void notify() = 0;
};

}  // namespace aircannect
