#include "SentFrameText.h"

#include <AnalyzerHelpers.h>

#include <cstdarg>
#include <cstdio>

namespace sent
{
namespace
{
std::string Fmt( const char* fmt, ... )
{
    char buf[ 256 ];
    va_list ap;
    va_start( ap, fmt );
    std::vsnprintf( buf, sizeof( buf ), fmt, ap );
    va_end( ap );
    return buf;
}

bool IsError( const Frame& f )
{
    return f.kind == FrameKind::CrcError || f.kind == FrameKind::Error || f.kind == FrameKind::BadCrc ||
           f.reason != ErrorReason::None;
}
}  // namespace

::Frame Pack( const Frame& f )
{
    ::Frame fr;
    fr.mStartingSampleInclusive = S64( f.start );
    fr.mEndingSampleInclusive = S64( f.end ) - 1;
    fr.mType = U8( f.kind );
    fr.mFlags = IsError( f ) ? DISPLAY_AS_ERROR_FLAG : 0;

    U64 d1 = U64( DataValue( f ) );
    d1 |= U64( f.status & 0xF ) << 32;
    d1 |= U64( f.crc & 0xF ) << 36;
    d1 |= U64( f.crc_calc & 0xF ) << 40;
    d1 |= U64( f.n_data & 0xF ) << 44;
    d1 |= U64( f.field ) << 48;
    d1 |= U64( f.value & 0xF ) << 56;
    d1 |= U64( f.has_summary ? 1 : 0 ) << 60;
    fr.mData1 = d1;

    double ps = f.tick_us * 1e6 + 0.5;
    if( ps > 4294967295.0 )
        ps = 4294967295.0;
    U64 d2 = U64( ps );
    U64 mid = f.pause_ticks;
    if( f.reason != ErrorReason::None )
    {
        double v = f.reason_value * 10.0 + 0.5;
        mid = v < 0 ? 0 : ( v > 16777215.0 ? 16777215 : U64( v ) );
    }
    d2 |= ( mid & 0xFFFFFF ) << 32;
    d2 |= U64( f.reason ) << 56;
    fr.mData2 = d2;
    return fr;
}

Frame Unpack( const ::Frame& fr )
{
    Frame f;
    f.kind = FrameKind( fr.mType );
    f.start = U64( fr.mStartingSampleInclusive );
    f.end = U64( fr.mEndingSampleInclusive + 1 );
    const U64 d1 = fr.mData1;
    f.status = U8( ( d1 >> 32 ) & 0xF );
    f.crc = U8( ( d1 >> 36 ) & 0xF );
    f.crc_calc = U8( ( d1 >> 40 ) & 0xF );
    f.n_data = U8( ( d1 >> 44 ) & 0xF );
    f.field = U8( ( d1 >> 48 ) & 0xFF );
    f.value = U8( ( d1 >> 56 ) & 0xF );
    f.has_summary = ( ( d1 >> 60 ) & 1 ) != 0;
    for( int i = 0; i < f.n_data && i < 8; ++i )
        f.data[ i ] = U8( ( d1 >> ( 4 * ( f.n_data - 1 - i ) ) ) & 0xF );
    const U64 d2 = fr.mData2;
    f.tick_us = double( d2 & 0xFFFFFFFFull ) * 1e-6;
    f.reason = ErrorReason( ( d2 >> 56 ) & 0xFF );
    const U64 mid = ( d2 >> 32 ) & 0xFFFFFF;
    if( f.reason != ErrorReason::None )
        f.reason_value = double( mid ) / 10.0;
    else
        f.pause_ticks = U32( mid );
    return f;
}

uint32_t DataValue( const Frame& f )
{
    uint32_t v = 0;
    for( int i = 0; i < f.n_data && i < 8; ++i )
        v = ( v << 4 ) | ( f.data[ i ] & 0xF );
    return v;
}

std::string FieldName( uint8_t field )
{
    if( field == kFieldStatus )
        return "S";
    if( field == kFieldCrc )
        return "CRC";
    return Fmt( "D%u", unsigned( field ) );
}

std::string ReasonText( const Frame& f )
{
    switch( f.reason )
    {
    case ErrorReason::None:
        return "";
    case ErrorReason::BadInterval:
        return Fmt( "pulse of %.1f ticks", f.reason_value );
    case ErrorReason::NoEdge:
        return Fmt( "no edge for %.0f ticks", f.reason_value );
    case ErrorReason::CutBySync:
        return "message cut short by sync";
    case ErrorReason::TooManyNibbles:
        return "more than 8 data nibbles";
    case ErrorReason::TooFewNibbles:
        return Fmt( "only %.0f nibbles", f.reason_value );
    }
    return "error";
}

std::string NibbleText( unsigned value, DisplayBase base )
{
    if( base == Decimal )
        return Fmt( "%u", value );
    if( base == Binary )
    {
        char b[ 5 ];
        for( int i = 0; i < 4; ++i )
            b[ i ] = ( value >> ( 3 - i ) ) & 1 ? '1' : '0';
        b[ 4 ] = 0;
        return b;
    }
    return Fmt( "%X", value & 0xF );
}

std::string DataText( const Frame& f, DisplayBase base )
{
    if( base == Decimal )
        return Fmt( "%u", unsigned( DataValue( f ) ) );
    if( base == Binary )
    {
        std::string s;
        for( int i = 0; i < f.n_data; ++i )
        {
            if( i )
                s += ' ';
            s += NibbleText( f.data[ i ], Binary );
        }
        return s;
    }
    std::string s;
    for( int i = 0; i < f.n_data; ++i )
        s += "0123456789ABCDEF"[ f.data[ i ] & 0xF ];
    return s;
}

const char* TypeName( FrameKind kind )
{
    switch( kind )
    {
    case FrameKind::Message:
        return "message";
    case FrameKind::CrcError:
        return "crc_error";
    case FrameKind::Error:
        return "error";
    case FrameKind::Sync:
        return "sync";
    case FrameKind::Nibble:
        return "nibble";
    case FrameKind::BadCrc:
        return "bad_crc";
    case FrameKind::Pause:
        return "pause";
    }
    return "frame";
}

std::vector<std::string> BubbleTexts( const Frame& f, DisplayBase base )
{
    std::vector<std::string> t;
    const std::string s = NibbleText( f.status, base );
    const std::string d = DataText( f, base );
    const std::string c = NibbleText( f.crc, base );
    const std::string cc = NibbleText( f.crc_calc, base );
    const std::string reason = ReasonText( f );
    switch( f.kind )
    {
    case FrameKind::Message:
        t.push_back( d );
        t.push_back( "D=" + d );
        t.push_back( "S=" + s + " D=" + d + " CRC=" + c );
        t.push_back( "S=" + s + " D=" + d + " CRC=" + c + Fmt( "  tick %.3fus", f.tick_us ) );
        break;
    case FrameKind::CrcError:
        t.push_back( "!" );
        t.push_back( "CRC ERR" );
        t.push_back( "CRC ERR D=" + d );
        t.push_back( "CRC ERR S=" + s + " D=" + d + " CRC=" + c + " calc=" + cc );
        break;
    case FrameKind::Error:
        t.push_back( "!" );
        t.push_back( "ERR" );
        t.push_back( "ERR: " + reason );
        break;
    case FrameKind::Sync:
        t.push_back( "S" );
        t.push_back( "SYNC" );
        t.push_back( Fmt( "SYNC %.3fus", f.tick_us ) );
        if( f.has_summary )
            t.push_back( Fmt( "SYNC %.3fus  ", f.tick_us ) + "S=" + s + " D=" + d + " CRC=" + c );
        break;
    case FrameKind::Nibble:
    case FrameKind::BadCrc:
    {
        const std::string v = NibbleText( f.value, base );
        const std::string name = FieldName( f.field );
        t.push_back( v );
        t.push_back( name + "=" + v );
        if( f.kind == FrameKind::BadCrc )
            t.push_back( name + "=" + v + " calc=" + NibbleText( f.crc_calc, base ) );
        break;
    }
    case FrameKind::Pause:
        t.push_back( "P" );
        t.push_back( "PAUSE" );
        t.push_back( Fmt( "PAUSE %u", unsigned( f.pause_ticks ) ) );
        break;
    }
    if( !reason.empty() && f.kind != FrameKind::Error )
        t.push_back( t.back() + "  ERR: " + reason );
    return t;
}

}  // namespace sent
