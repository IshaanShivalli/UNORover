#include "IR_Detection.h"

IR_Detection::IR_Detection(int left, int right) {
    leftPin = left;
    rightPin = right;

    pinMode(leftPin, INPUT);
    pinMode(rightPin, INPUT);
}

int IR_Detection::readLeft() {
    return analogRead(leftPin);
}

int IR_Detection::readRight() {
    return analogRead(rightPin);
}

bool IR_Detection::leftDetectsBlack() {
    return analogRead(leftPin) < 500;
}

bool IR_Detection::rightDetectsBlack() {
    return analogRead(rightPin) < 500;
}