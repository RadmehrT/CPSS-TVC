#ifndef path_h
#define path_h

class EvilIndex
{
private:
  int m_index;
public:
  static constexpr int VALUE_ERROR = -1;
  static constexpr int VALUE_TERM = -2;
  static constexpr int VALUE_WRAP = -3;

  static const EvilIndex TERM() { return EvilIndex(VALUE_TERM); };
  static const EvilIndex WRAP() { return EvilIndex(VALUE_WRAP); };
  static const EvilIndex ERROR() { return EvilIndex(VALUE_ERROR); };

  EvilIndex():
    m_index(0) 
  {};

  EvilIndex(int index) :
    m_index(index)
  {};


  bool isValid() const { return m_index >= 0; };
  bool isError() const { return m_index == EvilIndex::VALUE_ERROR; };
  bool isTerm() const { return m_index == EvilIndex::VALUE_TERM; };
  bool isWrap() const { return m_index == EvilIndex::VALUE_WRAP; };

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
  EvilIndex index;
};

struct ParametricFunction {
    float (*xFunc)(float t);
    float (*yFunc)(float t);
    EvilIndex index;
};

struct ParametricPath {
    ParametricFunction functions;
    unsigned long duration;
};

int getTargetIndex(const target targets[], target currentTarget);

target targetSelector(const target targets[], unsigned int targetCount,
                      int lastIndex, target currentTarget, float pitchError,
                      float yawError, float deadband);

#endif
