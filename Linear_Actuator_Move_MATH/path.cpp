#include "path.h"


#include "Arduino.h"

class Path {
    private:
        ParametricPath *paths;
    public:
        Path(ParametricPath path[]) : paths(path) {};

    ParametricPath getPathAtIndex(int index) {
        return paths[index];
    }

    ParametricPath* getPathArray() {
        return paths;
    }

    target getTargetAtTime(unsigned long time, unsigned long startingTime) {
        float t = (time - startingTime) / 1000.0f; // Convert milliseconds to seconds

        int counter = 0;
        while (t > paths[counter].duration) {
            counter++;
        }

        float x = paths[counter].functions.xFunc(t);
        float y = paths[counter].functions.yFunc(t);

        return {x, y, paths[counter].functions.index};

    };

};



// ---------- Target Selector -----------

int getTargetIndex(const target targets[], target currentTarget) {
  int count = 0; 
  while (currentTarget.xValue != targets[count].xValue 
        || currentTarget.yValue != targets[count].yValue) {

    count++;
   }

   if (targets[count].xValue != currentTarget.xValue 
        || targets[count].yValue != currentTarget.yValue) {
    return -1; // Not found
  }

  return count;
}

target targetSelector(const target targets[], unsigned int targetCount, 
                      int lastIndex, target currentTarget, float pitchError, 
                      float yawError, float deadband) {

  int targetIndex = getTargetIndex(targets, currentTarget);
    

    if (targetIndex < 0) {
        return {targets[0].xValue, targets[0].yValue, 0};
    }

    if (fabs(pitchError) <= deadband && fabs(yawError) <= deadband) {
        targetIndex++;
        if (targets[targetIndex].index.isWrap()) {
            targetIndex = 0; // Wrap around to the first target
        } else if (targets[targetIndex].index.isTerm()) {
          return {0, 0, EvilIndex::TERM()}; // Return a special value indicating termination
        }
    }
    
    return {targets[targetIndex].xValue, targets[targetIndex].yValue, targetIndex};
}
