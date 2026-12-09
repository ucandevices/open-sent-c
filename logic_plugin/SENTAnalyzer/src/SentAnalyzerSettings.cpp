#include "SentAnalyzerSettings.h"

#include <AnalyzerHelpers.h>

#include <cstdio>
#include <cstring>

namespace
{
const char* kArchiveTag = "SENT-J2716";
const U32 kArchiveVersion = 1;
const char* kChannelLabel = "SENT";

const double kTicks[] = { 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0,
                          12.0, 15.0, 20.0, 25.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 90.0 };
}  // namespace

SentAnalyzerSettings::SentAnalyzerSettings()
    : mInputChannel( UNDEFINED_CHANNEL ),
      mTickUs( 0.0 ),
      mDataNibbles( 0 ),
      mCrcCovers( 1 ),
      mCrcType( U32( sent::CrcType::Seed3 ) ),
      mShow( 0 )
{
    mInputChannelInterface.SetTitleAndTooltip( "SENT", "SENT signal (SAE J2716), decoded on falling edges" );
    mInputChannelInterface.SetChannel( mInputChannel );

    mTickInterface.SetTitleAndTooltip( "Tick period",
                                       "Nominal clock tick.  Auto finds it from the sync pulses; the tick is "
                                       "always measured again from each sync (56 ticks)." );
    mTickInterface.AddNumber( 0.0, "Auto (from sync pulses)", "Find the tick from the signal" );
    for( size_t i = 0; i < sizeof( kTicks ) / sizeof( kTicks[ 0 ] ); ++i )
    {
        char label[ 32 ];
        std::snprintf( label, sizeof( label ), "%g us", kTicks[ i ] );
        mTickInterface.AddNumber( kTicks[ i ], label, "Syncs within +/-35 % of 56 ticks are accepted" );
    }

    mNibblesInterface.SetTitleAndTooltip( "Data nibbles", "Data nibbles between the status and CRC nibbles" );
    mNibblesInterface.AddNumber( 0.0, "Auto (count per message)",
                                 "Count the nibbles of each message; the CRC tells a short pause pulse from a nibble" );
    for( int n = 1; n <= 8; ++n )
    {
        char label[ 8 ];
        std::snprintf( label, sizeof( label ), "%d", n );
        mNibblesInterface.AddNumber( double( n ), label, "" );
    }

    mCrcCoversInterface.SetTitleAndTooltip( "CRC covers", "Nibbles included in the CRC" );
    mCrcCoversInterface.AddNumber( 1.0, "Status and data nibbles", "CRC over the status nibble and the data nibbles" );
    mCrcCoversInterface.AddNumber( 0.0, "Data nibbles only", "CRC over the data nibbles (as in SAE J2716)" );

    mCrcTypeInterface.SetTitleAndTooltip( "CRC type", "CRC-4 variant" );
    mCrcTypeInterface.AddNumber( double( sent::CrcType::Seed3 ), "0x03 (J2716 APR2016)",
                                 "J2716 recommended CRC: seed 0101 with a trailing zero nibble" );
    mCrcTypeInterface.AddNumber( double( sent::CrcType::Seed5 ), "0x05 (field variant)", "Seed 5, used by some sensors" );
    mCrcTypeInterface.AddNumber( double( sent::CrcType::Legacy2008 ), "J2716 legacy (FEB2008)",
                                 "J2716 FEB2008 and older: seed 0101, no trailing zero nibble" );

    mShowInterface.SetTitleAndTooltip( "Show", "Frames to show" );
    mShowInterface.AddNumber( 0.0, "Messages", "One frame per SENT message" );
    mShowInterface.AddNumber( 1.0, "Messages and nibbles", "Sync, status, data, CRC and pause frames" );

    UpdateInterfacesFromSettings();

    AddInterface( &mInputChannelInterface );
    AddInterface( &mTickInterface );
    AddInterface( &mNibblesInterface );
    AddInterface( &mCrcCoversInterface );
    AddInterface( &mCrcTypeInterface );
    AddInterface( &mShowInterface );

    AddExportOption( 0, "Export as text/csv file" );
    AddExportExtension( 0, "csv", "csv" );

    ClearChannels();
    AddChannel( mInputChannel, kChannelLabel, false );
}

SentAnalyzerSettings::~SentAnalyzerSettings()
{
}

bool SentAnalyzerSettings::SetSettingsFromInterfaces()
{
    mInputChannel = mInputChannelInterface.GetChannel();
    mTickUs = mTickInterface.GetNumber();
    mDataNibbles = U32( mNibblesInterface.GetNumber() + 0.5 );
    mCrcCovers = U32( mCrcCoversInterface.GetNumber() + 0.5 );
    mCrcType = U32( mCrcTypeInterface.GetNumber() + 0.5 );
    mShow = U32( mShowInterface.GetNumber() + 0.5 );

    ClearChannels();
    AddChannel( mInputChannel, kChannelLabel, true );
    return true;
}

void SentAnalyzerSettings::UpdateInterfacesFromSettings()
{
    mInputChannelInterface.SetChannel( mInputChannel );
    mTickInterface.SetNumber( mTickUs );
    mNibblesInterface.SetNumber( double( mDataNibbles ) );
    mCrcCoversInterface.SetNumber( double( mCrcCovers ) );
    mCrcTypeInterface.SetNumber( double( mCrcType ) );
    mShowInterface.SetNumber( double( mShow ) );
}

void SentAnalyzerSettings::LoadSettings( const char* settings )
{
    SimpleArchive archive;
    archive.SetString( settings );

    const char* tag = nullptr;
    U32 version = 0;
    if( archive >> &tag && tag && std::strcmp( tag, kArchiveTag ) == 0 && archive >> version && version >= 1 )
    {
        archive >> mInputChannel;
        archive >> mTickUs;
        archive >> mDataNibbles;
        archive >> mCrcCovers;
        archive >> mCrcType;
        archive >> mShow;
    }
    if( mDataNibbles > 8 )
        mDataNibbles = 0;
    if( mCrcType > U32( sent::CrcType::Legacy2008 ) )
        mCrcType = 0;

    ClearChannels();
    AddChannel( mInputChannel, kChannelLabel, true );
    UpdateInterfacesFromSettings();
}

const char* SentAnalyzerSettings::SaveSettings()
{
    SimpleArchive archive;
    archive << kArchiveTag;
    archive << kArchiveVersion;
    archive << mInputChannel;
    archive << mTickUs;
    archive << mDataNibbles;
    archive << mCrcCovers;
    archive << mCrcType;
    archive << mShow;
    return SetReturnString( archive.GetString() );
}

sent::Config SentAnalyzerSettings::DecoderConfig( U32 sample_rate_hz ) const
{
    sent::Config c;
    c.sample_rate_hz = double( sample_rate_hz );
    c.tick_us = mTickUs;
    c.data_nibbles = int( mDataNibbles );
    c.crc_with_status = mCrcCovers != 0;
    c.crc_type = sent::CrcType( mCrcType );
    c.show_nibbles = mShow != 0;
    return c;
}

double SentAnalyzerSettings::SimulationTickUs() const
{
    return mTickUs > 0.0 ? mTickUs : 3.0;
}

int SentAnalyzerSettings::SimulationNibbles() const
{
    return mDataNibbles > 0 ? int( mDataNibbles ) : 6;
}
