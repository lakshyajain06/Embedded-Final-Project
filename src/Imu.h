#pragma once

#include "MotionDetector.h"

enum class ReadResult { valid, failed, clipped };

bool startImu();
ReadResult readMotion(MotionSample& sample);
