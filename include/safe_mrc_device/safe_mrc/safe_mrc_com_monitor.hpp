/**************************************************
 * Copyright (c) 2025 Wenbo Li
 * University of Science and Technology of China
 *
 * This file is part of the SafeMRC project.
 * Distributed under the MIT License.
 **************************************************/

#pragma once

#include "stdint.h"

class SafeMRCComMonitor {
public:
    SafeMRCComMonitor() = default;
    ~SafeMRCComMonitor() = default;

    uint32_t getSendCount() const { return SendCount_; }
    uint32_t getReceiveCount() const { return ReceiveCount_; }
    float getComSuccessRate() const { return ComSuccessRate_; }

    void recordSend(){
        SendCount_++;
        if(SendCount_ == 0) SendCount_ = 1; //avoid overflow
    }

    void recordReceive(){
        ReceiveCount_++;
        if(ReceiveCount_ == 0) ReceiveCount_ = 1; //avoid overflow
    }

private:
    uint32_t SendCount_ = 0;
    uint32_t ReceiveCount_ = 0;
    float ComSuccessRate_ = 0.0;
};