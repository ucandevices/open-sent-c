#ifndef SENT_ANALYZER_H
#define SENT_ANALYZER_H

#include <Analyzer.h>

#include <memory>

#include "SentAnalyzerResults.h"
#include "SentAnalyzerSettings.h"
#include "SentDecoder.h"
#include "SentSimulationDataGenerator.h"

class ANALYZER_EXPORT SentAnalyzer : public Analyzer2
{
  public:
    SentAnalyzer();
    virtual ~SentAnalyzer();

    virtual void SetupResults();
    virtual void WorkerThread();

    virtual U32 GenerateSimulationData( U64 newest_sample_requested, U32 sample_rate, SimulationChannelDescriptor** simulation_channels );
    virtual U32 GetMinimumSampleRateHz();

    virtual const char* GetAnalyzerName() const;
    virtual bool NeedsRerun();

  protected:
    struct Sink : sent::FrameSink
    {
        SentAnalyzer* owner = nullptr;
        bool dirty = false;
        void OnFrame( const sent::Frame& frame ) override;
    };
    void AddSentFrame( const sent::Frame& frame );

    SentAnalyzerSettings mSettings;
    std::unique_ptr<SentAnalyzerResults> mResults;
    AnalyzerChannelData* mSent;
    Sink mSink;

    SentSimulationDataGenerator mSimulationDataGenerator;
    bool mSimulationInitialized;
};

extern "C" ANALYZER_EXPORT const char* __cdecl GetAnalyzerName();
extern "C" ANALYZER_EXPORT Analyzer* __cdecl CreateAnalyzer();
extern "C" ANALYZER_EXPORT void __cdecl DestroyAnalyzer( Analyzer* analyzer );

#endif  // SENT_ANALYZER_H
