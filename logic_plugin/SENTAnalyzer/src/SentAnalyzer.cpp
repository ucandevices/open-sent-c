#include "SentAnalyzer.h"

#include <AnalyzerChannelData.h>
#include <AnalyzerHelpers.h>

#include <cmath>
#include <string>

#include "SentFrameText.h"

namespace
{
const char* kAnalyzerName = "SENT (SAE J2716)";
}

SentAnalyzer::SentAnalyzer() : Analyzer2(), mSettings(), mSent( nullptr ), mSimulationInitialized( false )
{
    SetAnalyzerSettings( &mSettings );
    UseFrameV2();
    mSink.owner = this;
}

SentAnalyzer::~SentAnalyzer()
{
    KillThread();
}

void SentAnalyzer::SetupResults()
{
    // called before each run: the same instance may be run several times
    mResults.reset( new SentAnalyzerResults( this, &mSettings ) );
    SetAnalyzerResults( mResults.get() );
    mResults->AddChannelBubblesWillAppearOn( mSettings.mInputChannel );
}

void SentAnalyzer::WorkerThread()
{
    sent::Decoder decoder( mSettings.DecoderConfig( GetSampleRate() ), &mSink );
    mSink.dirty = false;
    mSent = GetAnalyzerChannelData( mSettings.mInputChannel );

    if( mSent->GetBitState() == BIT_LOW )
        mSent->AdvanceToNextEdge();

    for( ;; )
    {
        mSent->AdvanceToNextEdge();  // falling edge
        const U64 fall = mSent->GetSampleNumber();
        const U64 rise = mSent->GetSampleOfNextEdge();
        decoder.OnFallingEdge( fall, rise );
        if( mSink.dirty )
        {
            mSink.dirty = false;
            mResults->CommitResults();
        }
        ReportProgress( fall );
        mSent->AdvanceToNextEdge();  // rising edge
        CheckIfThreadShouldExit();
    }
}

void SentAnalyzer::Sink::OnFrame( const sent::Frame& frame )
{
    owner->AddSentFrame( frame );
    dirty = true;
}

void SentAnalyzer::AddSentFrame( const sent::Frame& f )
{
    mResults->AddFrame( sent::Pack( f ) );

    FrameV2 v2;
    const bool summary = f.kind == sent::FrameKind::Message || f.kind == sent::FrameKind::CrcError || f.has_summary;
    const double tick = std::floor( f.tick_us * 1000.0 + 0.5 ) / 1000.0;
    if( summary )
    {
        v2.AddString( "status", sent::NibbleText( f.status, Hexadecimal ).c_str() );
        v2.AddString( "data", sent::DataText( f, Hexadecimal ).c_str() );
        v2.AddString( "crc", sent::NibbleText( f.crc, Hexadecimal ).c_str() );
        if( f.crc != f.crc_calc )
            v2.AddString( "crc_calc", sent::NibbleText( f.crc_calc, Hexadecimal ).c_str() );
        v2.AddInteger( "nibbles", f.n_data );
        v2.AddDouble( "tick_us", tick );
    }
    else if( f.kind == sent::FrameKind::Sync )
        v2.AddDouble( "tick_us", tick );
    else if( f.kind == sent::FrameKind::Nibble || f.kind == sent::FrameKind::BadCrc )
    {
        v2.AddString( "field", sent::FieldName( f.field ).c_str() );
        v2.AddString( "value", sent::NibbleText( f.value, Hexadecimal ).c_str() );
        if( f.kind == sent::FrameKind::BadCrc )
            v2.AddString( "crc_calc", sent::NibbleText( f.crc_calc, Hexadecimal ).c_str() );
    }
    else if( f.kind == sent::FrameKind::Pause )
        v2.AddInteger( "ticks", f.pause_ticks );
    if( f.reason != sent::ErrorReason::None )
        v2.AddString( "error", sent::ReasonText( f ).c_str() );

    mResults->AddFrameV2( v2, sent::TypeName( f.kind ), f.start, f.end - 1 );
}

bool SentAnalyzer::NeedsRerun()
{
    return false;
}

U32 SentAnalyzer::GenerateSimulationData( U64 minimum_sample_index, U32 device_sample_rate,
                                          SimulationChannelDescriptor** simulation_channels )
{
    if( !mSimulationInitialized )
    {
        mSimulationDataGenerator.Initialize( GetSimulationSampleRate(), &mSettings );
        mSimulationInitialized = true;
    }
    return mSimulationDataGenerator.GenerateSimulationData( minimum_sample_index, device_sample_rate, simulation_channels );
}

U32 SentAnalyzer::GetMinimumSampleRateHz()
{
    // 4 samples per tick
    return U32( 4.0 / ( mSettings.SimulationTickUs() * 1e-6 ) + 0.5 );
}

const char* SentAnalyzer::GetAnalyzerName() const
{
    return kAnalyzerName;
}

const char* GetAnalyzerName()
{
    return kAnalyzerName;
}

Analyzer* CreateAnalyzer()
{
    return new SentAnalyzer();
}

void DestroyAnalyzer( Analyzer* analyzer )
{
    delete analyzer;
}
