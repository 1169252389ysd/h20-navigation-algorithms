#include <cassert>
#include <cmath>

#include "../src/clock_translator.hpp"

int main()
{
  b2w::ClockTranslator translator;
  constexpr double base = 1792123000.0;
  for (int i = 0; i < 80; ++i) {
    const double arrival = base + i * 0.1;
    const double jitter = (i % 7 == 0) ? 0.003 : -0.001;
    const auto result = translator.translate(arrival + 40.66 + jitter, arrival);
    assert(result.converged == (i >= 20));
    if (i >= 30) {
      assert(std::fabs(result.stamp - arrival) < 0.01);
    }
  }
  // Simulate a source-clock reset. The estimator must not stay anchored to
  // the old 40.66 s offset after enough new samples arrive.
  bool recovered = false;
  for (int i = 0; i < 50; ++i) {
    const double arrival = base + 8.0 + i * 0.1;
    const auto result = translator.translate(arrival + 1.25, arrival);
    if (i > 30 && result.converged &&
      std::fabs(result.stamp - arrival) < 0.01)
    {
      recovered = true;
    }
  }
  assert(recovered);
}
