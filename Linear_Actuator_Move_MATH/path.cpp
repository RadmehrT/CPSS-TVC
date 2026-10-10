#include "path.h"
#include "Arduino.h"
#include <stdint.h>

Path::Path(ParametricPath paths[], unsigned int pathCount)
    : paths(paths), pathCount(pathCount) {}

ParametricPath Path::getPathAtIndex(int index) {
    if (!paths || index < 0 || static_cast<unsigned int>(index) >= pathCount) {
        return {{nullptr, nullptr, EvilIndex::ERROR()}, 0};
    }
    return paths[index];
}

ParametricPath* Path::getPathArray() {
    return paths;
}

target Path::getTargetAtTime(unsigned long time, unsigned long startingTime) {
    unsigned long pathTime = 0;
    ParametricPath path = getCurrentPath(paths, pathCount, startingTime, time, &pathTime);
    if (!path.functions.index.isValid() || !path.functions.xFunc || !path.functions.yFunc) {
        return {0, 0, path.functions.index.isValid() ? EvilIndex::ERROR() : path.functions.index};
    }
    return {path.functions.xFunc(pathTime), path.functions.yFunc(pathTime), path.functions.index};
}

ParametricPath getCurrentPath(const ParametricPath paths[], unsigned int pathCount,
                              unsigned long start, unsigned long now,
                              unsigned long *pathTime) {
    if (pathTime) {
        *pathTime = 0;
    }
    if (!paths || pathCount == 0) {
        return {{nullptr, nullptr, EvilIndex::ERROR()}, 0};
    }
    uint64_t elapsed = now - start;
    uint64_t cycleDuration = 0;
    unsigned int counter = 0;
    while (counter < pathCount) {
        const ParametricPath &path = paths[counter];
        if (path.functions.index.isWrap()) {
            if (cycleDuration == 0) {
                return {{nullptr, nullptr, EvilIndex::ERROR()}, 0};
            }
            elapsed %= cycleDuration;
            cycleDuration = 0;
            counter = 0;
            continue;
        }
        if (!path.functions.index.isValid()) {
            return path;
        }
        uint64_t durationMs = static_cast<uint64_t>(path.duration) * 1000;
        if (elapsed < durationMs) {
            if (pathTime) {
                *pathTime = static_cast<unsigned long>(elapsed);
            }
            return path;
        }
        elapsed -= durationMs;
        cycleDuration += durationMs;
        ++counter;
    }
    return {{nullptr, nullptr, EvilIndex::TERM()}, 0};
}

int getTargetIndex(const target targets[], unsigned int targetCount, target currentTarget) {
    if (!targets) {
        return -1;
    }
    for (unsigned int i = 0; i < targetCount; ++i) {
        if (targets[i].index.getIndex() == currentTarget.index.getIndex()) {
            return i;
        }
    }
    return -1;
}

target targetSelector(const target targets[], unsigned int targetCount,
                      int lastIndex, target currentTarget, float pitchError,
                      float yawError, float deadband) {
    if (!targets || targetCount == 0) {
        return {0, 0, EvilIndex::ERROR()};
    }
    if (currentTarget.index.isTerm() || currentTarget.index.isError()) {
        return currentTarget;
    }
    int targetIndex = -1;
    if (lastIndex >= 0 && static_cast<unsigned int>(lastIndex) < targetCount &&
        targets[lastIndex].index.getIndex() == currentTarget.index.getIndex()) {
        targetIndex = lastIndex;
    } else {
        targetIndex = getTargetIndex(targets, targetCount, currentTarget);
    }
    if (targetIndex < 0) {
        return targets[0];
    }
    if (fabs(pitchError) <= deadband && fabs(yawError) <= deadband) {
        ++targetIndex;
        if (static_cast<unsigned int>(targetIndex) >= targetCount) {
            return {0, 0, EvilIndex::TERM()};
        }
        if (targets[targetIndex].index.isWrap()) {
            return targets[0];
        }
    }
    return targets[targetIndex];
}
