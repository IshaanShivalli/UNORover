#ifndef IR_DETECTION_H
#define IR_DETECTION_H

#include <Arduino.h>

class IR_Detection {
private:
    int leftPin;
    int rightPin;

public:
    IR_Detection(int left, int right);

    int readLeft();
    int readRight();

    bool leftDetectsBlack();
    bool rightDetectsBlack();
};

#endif