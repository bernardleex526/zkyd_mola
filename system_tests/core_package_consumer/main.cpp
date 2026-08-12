#include "zkyd_mola/engine/engine.hpp"

int main() {
  const zkyd::Engine engine;
  return engine.state() == zkyd::EngineState::Created ? 0 : 1;
}
