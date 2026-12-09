#ifndef SENT_SIMULATION_DATA_GENERATOR_H
#define SENT_SIMULATION_DATA_GENERATOR_H

#include <SimulationChannelDescriptor.h>

class SentAnalyzerSettings;

// SENT messages with the analyzer's settings (Auto: 3 us tick, 6 data
// nibbles): two 12-bit ramps, a rolling status nibble and the right CRC.
class SentSimulationDataGenerator
{
  public:
    SentSimulationDataGenerator();
    ~SentSimulationDataGenerator();

    void Initialize( U32 simulation_sample_rate, SentAnalyzerSettings* settings );
    U32 GenerateSimulationData( U64 newest_sample_requested, U32 sample_rate, SimulationChannelDescriptor** simulation_channel );

  protected:
    void CreateMessage();
    void AdvanceTo( double sample );

    SentAnalyzerSettings* mSettings;
    U32 mSimulationSampleRateHz;
    SimulationChannelDescriptor mSent;
    double mTime;     // next falling edge, in samples
    double mSpt;      // samples per tick
    U32 mCounter;
};

#endif  // SENT_SIMULATION_DATA_GENERATOR_H
