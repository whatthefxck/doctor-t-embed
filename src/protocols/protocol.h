#pragma once
#include <Arduino.h>
#include <vector>
#include "vehicles_common.h"

class Protocol {
public:
    typedef void (*HitFn)(Protocol *self, void *ctx);

    virtual ~Protocol() {}

    virtual const char *name() const = 0;

    virtual void reset() = 0;
    virtual void feed(bool level, uint32_t duration) = 0;
    virtual void setHit(HitFn fn, void *ctx) = 0;

    virtual String info() const = 0;
    virtual String listLine() const = 0;
    virtual String signature() const = 0;

    virtual int buttonCount() const = 0;
    virtual const char *buttonLabel(int i) const = 0;
    virtual int currentButton() const = 0;
    virtual void setButton(int i) = 0;

    virtual uint32_t counter() const = 0;
    virtual void setCounter(uint32_t c) = 0;

    virtual std::vector<PulseStep> buildTx() = 0;

    virtual String serialize() const = 0;
    virtual bool deserialize(const String &s) = 0;

    virtual Protocol *clone() const = 0;
};
