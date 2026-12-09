#include "SentSimulationDataGenerator.h"

#include <AnalyzerHelpers.h>

#include <vector>

#include "SentAnalyzerSettings.h"
#include "SentDecoder.h"

SentSimulationDataGenerator::SentSimulationDataGenerator()
    : mSettings( nullptr ), mSimulationSampleRateHz( 0 ), mTime( 0.0 ), mSpt( 1.0 ), mCounter( 0 )
{
}

SentSimulationDataGenerator::~SentSimulationDataGenerator()
{
}

void SentSimulationDataGenerator::Initialize( U32 simulation_sample_rate, SentAnalyzerSettings* settings )
{
    mSimulationSampleRateHz = simulation_sample_rate;
    mSettings = settings;
    mSpt = settings->SimulationTickUs() * 1e-6 * double( simulation_sample_rate );
    mTime = 20.0 * mSpt;
    mCounter = 0;

    mSent.SetChannel( mSettings->mInputChannel );
    mSent.SetSampleRate( simulation_sample_rate );
    mSent.SetInitialBitState( BIT_HIGH );
}

U32 SentSimulationDataGenerator::GenerateSimulationData( U64 largest_sample_requested, U32 sample_rate,
                                                         SimulationChannelDescriptor** simulation_channel )
{
    const U64 target = AnalyzerHelpers::AdjustSimulationTargetSample( largest_sample_requested, sample_rate, mSimulationSampleRateHz );
    while( mSent.GetCurrentSampleNumber() < target )
        CreateMessage();
    *simulation_channel = &mSent;
    return 1;
}

void SentSimulationDataGenerator::AdvanceTo( double sample )
{
    const U64 target = U64( sample + 0.5 );
    const U64 now = mSent.GetCurrentSampleNumber();
    if( target > now )
        mSent.Advance( U32( target - now ) );
}

void SentSimulationDataGenerator::CreateMessage()
{
    const int n = mSettings->SimulationNibbles();
    const U32 a = ( mCounter * 37u ) & 0xFFFu;
    const U32 b = 0xFFFu - a;
    const U32 value = ( a << 12 ) | b;  // two 12-bit signals, 6 nibbles

    uint8_t data[ 8 ];
    for( int i = 0; i < n; ++i )
    {
        const int shift = 4 * ( 5 - ( i % 6 ) );
        data[ i ] = uint8_t( ( value >> shift ) & 0xF );
    }
    const uint8_t status = uint8_t( mCounter & 0x3 );
    const sent::Config cfg = mSettings->DecoderConfig( mSimulationSampleRateHz );
    const uint8_t crc = sent::Crc4( status, data, n, cfg.crc_with_status, cfg.crc_type );
    ++mCounter;

    const std::vector<int> ticks = sent::MessageTicks( status, data, n, crc );
    for( size_t i = 0; i < ticks.size(); ++i )
    {
        AdvanceTo( mTime );
        mSent.TransitionIfNeeded( BIT_LOW );
        AdvanceTo( mTime + 5.0 * mSpt );
        mSent.TransitionIfNeeded( BIT_HIGH );
        mTime += double( ticks[ i ] ) * mSpt;
    }
}
