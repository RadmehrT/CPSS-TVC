#ifndef path_h
#define path_h

class ExIndex
{
private:
  int m_index;
public:
  static constexpr int VALUE_ERROR = -1;
  static constexpr int VALUE_TERM = -2;
  static constexpr int VALUE_WRAP = -3;

  static const ExIndex TERM() { return ExIndex(VALUE_TERM); };
  static const ExIndex WRAP() { return ExIndex(VALUE_WRAP); };
  static const ExIndex ERROR() { return ExIndex(VALUE_ERROR); };

  ExIndex():
    m_index(0)
  {};

  ExIndex(int index) :
    m_index(index)
  {};


  bool isValid() const { return m_index >= 0; };
  bool isError() const { return m_index == ExIndex::VALUE_ERROR; };
  bool isTerm() const { return m_index == ExIndex::VALUE_TERM; };
  bool isWrap() const { return m_index == ExIndex::VALUE_WRAP; };

  // increment index
  void increment() { if (isValid()) { ++m_index; } };
  // decrement index
  void decrement() { if (isValid()) { --m_index; } }

  // gets raw index
  int getIndex() const { return m_index; };
  int* getIndexPtr() { return &m_index; };
};

struct target {
  float xValue;
  float yValue;
  ExIndex index;
};

struct ParametricFunction {
    float (*xFunc)(float t);
    float (*yFunc)(float t);
    ExIndex index;
};

struct ParametricPath {
    ParametricFunction functions;
    unsigned long duration;
};

ParametricPath getCurrentPath(const ParametricPath paths[], unsigned int pathCount,
                              unsigned long start, unsigned long now,
                              unsigned long *pathTime = nullptr);

class Path {
  private:
    ParametricPath *paths;
    unsigned int pathCount;
  public:
    Path(ParametricPath paths[], unsigned int pathCount);
    template <unsigned int N>
    Path(ParametricPath (&paths)[N]) : paths(paths), pathCount(N) {}
    ParametricPath getPathAtIndex(int index);
    ParametricPath* getPathArray();
    target getTargetAtTime(unsigned long time, unsigned long startingTime);
};

int getTargetIndex(const target targets[], unsigned int targetCount, target currentTarget);

target targetSelector(const target targets[], unsigned int targetCount,
                      int lastIndex, target currentTarget, float pitchError,
                      float yawError, float deadband);

#endif
