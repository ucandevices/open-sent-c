// Stand-alone driver for the SENT decoder core, used by test_sent_lla.py.
//
//   sent_decode_cli RATE TICK_US NIBBLES WITH_STATUS CRC_TYPE SHOW_NIBBLES [REPEAT]
//
// stdin : one "fall rise" sample pair per line (falling edge, next rising edge)
// stdout: one line per frame
//   kind start end status data crc crc_calc n_data tick_us field value pause reason reason_value
//   kind: M message, C CRC error, E error, S sync, N nibble, B bad CRC, P pause
// stderr: "# tick_us <locked tick>" and "# decode_ms <time per pass>"
#include "../src/SentDecoder.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace
{
struct Collector : sent::FrameSink
{
    std::vector<sent::Frame> frames;
    bool keep = true;
    void OnFrame( const sent::Frame& f ) override
    {
        if( keep )
            frames.push_back( f );
    }
};

const char* KindCode( sent::FrameKind k )
{
    switch( k )
    {
    case sent::FrameKind::Message:
        return "M";
    case sent::FrameKind::CrcError:
        return "C";
    case sent::FrameKind::Error:
        return "E";
    case sent::FrameKind::Sync:
        return "S";
    case sent::FrameKind::Nibble:
        return "N";
    case sent::FrameKind::BadCrc:
        return "B";
    case sent::FrameKind::Pause:
        return "P";
    }
    return "?";
}
}  // namespace

int main( int argc, char** argv )
{
    if( argc < 7 )
    {
        std::fprintf( stderr, "usage: %s RATE TICK_US NIBBLES WITH_STATUS CRC_TYPE SHOW_NIBBLES [REPEAT]\n", argv[ 0 ] );
        return 2;
    }
    sent::Config cfg;
    cfg.sample_rate_hz = std::atof( argv[ 1 ] );
    cfg.tick_us = std::atof( argv[ 2 ] );
    cfg.data_nibbles = std::atoi( argv[ 3 ] );
    cfg.crc_with_status = std::atoi( argv[ 4 ] ) != 0;
    cfg.crc_type = sent::CrcType( std::atoi( argv[ 5 ] ) );
    cfg.show_nibbles = std::atoi( argv[ 6 ] ) != 0;
    const int repeat = argc > 7 ? std::atoi( argv[ 7 ] ) : 1;

    std::vector<unsigned long long> falls, rises;
    unsigned long long f, r;
    while( std::scanf( "%llu %llu", &f, &r ) == 2 )
    {
        falls.push_back( f );
        rises.push_back( r );
    }

    Collector out;
    double tick_us = 0.0;
    double best_ms = 1e30;
    for( int pass = 0; pass < repeat; ++pass )
    {
        out.keep = pass == 0;
        sent::Decoder dec( cfg, &out );
        const auto t0 = std::chrono::steady_clock::now();
        for( size_t i = 0; i < falls.size(); ++i )
            dec.OnFallingEdge( falls[ i ], rises[ i ] );
        const double ms = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - t0 ).count();
        if( ms < best_ms )
            best_ms = ms;
        tick_us = dec.TickUs();
    }

    for( const sent::Frame& fr : out.frames )
    {
        char data[ 9 ] = "-";
        if( fr.has_summary && fr.n_data > 0 )
        {
            for( int i = 0; i < fr.n_data; ++i )
                data[ i ] = "0123456789ABCDEF"[ fr.data[ i ] & 0xF ];
            data[ fr.n_data ] = 0;
        }
        std::printf( "%s %llu %llu %X %s %X %X %d %.4f %d %X %u %d %.2f\n", KindCode( fr.kind ), ( unsigned long long )fr.start,
                     ( unsigned long long )fr.end, fr.status, data, fr.crc, fr.crc_calc, fr.n_data, fr.tick_us, fr.field, fr.value,
                     fr.pause_ticks, int( fr.reason ), fr.reason_value );
    }
    std::fprintf( stderr, "# tick_us %.4f\n# decode_ms %.3f\n", tick_us, best_ms );
    return 0;
}
