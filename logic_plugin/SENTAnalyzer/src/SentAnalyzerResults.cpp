#include "SentAnalyzerResults.h"

#include <AnalyzerHelpers.h>

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "SentAnalyzer.h"
#include "SentAnalyzerSettings.h"
#include "SentFrameText.h"

SentAnalyzerResults::SentAnalyzerResults( SentAnalyzer* analyzer, SentAnalyzerSettings* settings )
    : AnalyzerResults(), mSettings( settings ), mAnalyzer( analyzer )
{
}

SentAnalyzerResults::~SentAnalyzerResults()
{
}

void SentAnalyzerResults::GenerateBubbleText( U64 frame_index, Channel& /*channel*/, DisplayBase display_base )
{
    ClearResultStrings();
    const sent::Frame f = sent::Unpack( GetFrame( frame_index ) );
    const std::vector<std::string> texts = sent::BubbleTexts( f, display_base );
    for( size_t i = 0; i < texts.size(); ++i )
        AddResultString( texts[ i ].c_str() );
}

void SentAnalyzerResults::GenerateExportFile( const char* file, DisplayBase display_base, U32 /*export_type_user_id*/ )
{
    std::ofstream out( file, std::ios::out );
    const U64 trigger_sample = mAnalyzer->GetTriggerSample();
    const U32 sample_rate = mAnalyzer->GetSampleRate();

    out << "Time [s],Type,Field,Status,Data,CRC,CRC calc,Data nibbles,Tick [us],Pause [ticks],Error" << std::endl;
    const U64 num_frames = GetNumFrames();
    for( U64 i = 0; i < num_frames; i++ )
    {
        const sent::Frame f = sent::Unpack( GetFrame( i ) );
        char time_str[ 128 ];
        AnalyzerHelpers::GetTimeString( f.start, trigger_sample, sample_rate, time_str, sizeof( time_str ) );

        const bool summary = f.kind == sent::FrameKind::Message || f.kind == sent::FrameKind::CrcError || f.has_summary;
        const bool nibble = f.kind == sent::FrameKind::Nibble || f.kind == sent::FrameKind::BadCrc;
        char tick[ 32 ] = "";
        if( f.tick_us > 0.0 )
            std::snprintf( tick, sizeof( tick ), "%.4f", f.tick_us );

        out << time_str << ',' << sent::TypeName( f.kind ) << ',';
        out << ( nibble ? sent::FieldName( f.field ) : "" ) << ',';
        if( summary )
            out << sent::NibbleText( f.status, display_base ) << ',' << sent::DataText( f, display_base ) << ','
                << sent::NibbleText( f.crc, display_base ) << ','
                << ( f.crc != f.crc_calc ? sent::NibbleText( f.crc_calc, display_base ) : "" ) << ',' << unsigned( f.n_data );
        else if( nibble )
        {
            const std::string v = sent::NibbleText( f.value, display_base );
            const bool is_crc = f.field == sent::kFieldCrc;
            out << ( f.field == sent::kFieldStatus ? v : "" ) << ','
                << ( f.field != sent::kFieldStatus && !is_crc ? v : "" ) << ',' << ( is_crc ? v : "" ) << ','
                << ( f.kind == sent::FrameKind::BadCrc ? sent::NibbleText( f.crc_calc, display_base ) : "" ) << ',';
        }
        else
            out << ",,,,";
        out << ',' << tick << ',';
        if( f.kind == sent::FrameKind::Pause )
            out << f.pause_ticks;
        out << ',' << sent::ReasonText( f ) << std::endl;

        if( UpdateExportProgressAndCheckForCancel( i, num_frames ) )
            return;
    }
}

void SentAnalyzerResults::GenerateFrameTabularText( U64 frame_index, DisplayBase display_base )
{
    ClearTabularText();
    const sent::Frame f = sent::Unpack( GetFrame( frame_index ) );
    const std::vector<std::string> texts = sent::BubbleTexts( f, display_base );
    if( !texts.empty() )
        AddTabularText( texts.back().c_str() );
}

void SentAnalyzerResults::GeneratePacketTabularText( U64 /*packet_id*/, DisplayBase /*display_base*/ )
{
}

void SentAnalyzerResults::GenerateTransactionTabularText( U64 /*transaction_id*/, DisplayBase /*display_base*/ )
{
}
