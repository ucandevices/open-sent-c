#include "SentDecoder.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace sent
{
namespace
{
const uint8_t kCrcLut[ 16 ] = { 0, 13, 7, 10, 14, 3, 9, 4, 1, 12, 6, 11, 15, 2, 8, 5 };

const double kSyncTicks = 56.0;
const double kSyncTol = 0.35;      // sync window around the nominal tick
const double kNibbleLo = 11.5;     // 12..27 ticks, rounded
const double kNibbleHi = 27.5;
const double kPauseMax = 768.5;    // J2716 pause pulse: 12..768 ticks
const double kGlitchTicks = 8.0;   // falling edge this close to the last one: dropped
const double kLowMinTicks = 2.0;   // low pulse shorter than this: glitch (J2716: >= 4)
const int kMaxData = 8;

// tick search
const double kSyncMatch = 0.05;    // two syncs of one stream differ by < 5 %
const double kMinTickUs = 0.25;
const double kMaxTickUs = 200.0;
const size_t kSearchKeep = 64;
const uint32_t kUnlockEdges = 48;  // edges without a decoded message before searching again
}  // namespace

uint8_t Crc4( uint8_t status, const uint8_t* data, int n_data, bool with_status, CrcType type )
{
    if( type == CrcType::Legacy2008 )
    {
        uint8_t crc = 5;
        if( with_status )
            crc = kCrcLut[ crc ] ^ ( status & 0xF );
        for( int i = 0; i < n_data; ++i )
            crc = kCrcLut[ crc ] ^ ( data[ i ] & 0xF );
        return crc;
    }
    uint8_t crc = type == CrcType::Seed5 ? 5 : 3;
    if( with_status )
        crc = kCrcLut[ crc ^ ( status & 0xF ) ];
    for( int i = 0; i < n_data; ++i )
        crc = kCrcLut[ crc ^ ( data[ i ] & 0xF ) ];
    return crc;
}

std::vector<int> MessageTicks( uint8_t status, const uint8_t* data, int n_data, uint8_t crc )
{
    std::vector<int> ticks;
    ticks.reserve( n_data + 3 );
    ticks.push_back( 56 );
    ticks.push_back( 12 + ( status & 0xF ) );
    for( int i = 0; i < n_data; ++i )
        ticks.push_back( 12 + ( data[ i ] & 0xF ) );
    ticks.push_back( 12 + ( crc & 0xF ) );
    return ticks;
}

Decoder::Decoder( const Config& config, FrameSink* sink )
    : mCfg( config ),
      mSink( sink ),
      mAutoTick( !( config.tick_us > 0.0 ) ),
      mAutoNibbles( config.data_nibbles <= 0 ),
      mLocked( false ),
      mSearchBase( 0 ),
      mNominal( 0.0 ),
      mSyncLo( 0.0 ),
      mSyncHi( 0.0 ),
      mGap( 0.0 ),
      mLowMin( 0.0 ),
      mState( WaitSync ),
      mHavePrev( false ),
      mPrev( 0 ),
      mMsgSpt( 1.0 ),
      mLastMsgSpt( 1.0 ),
      mInvMsgSpt( 1.0 ),
      mAfterMessage( false ),
      mNibbleLock( 0 ),
      mSawGap( false ),
      mLockDoubt( 0 ),
      mZeroPauseRun( 0 ),
      mEdgesSinceGood( 0 ),
      mPending( false ),
      mPendingSpt( 1.0 ),
      mPendingC1( 0 ),
      mPendingC2( 0 )
{
    if( mCfg.data_nibbles > kMaxData )
        mCfg.data_nibbles = kMaxData;
    if( !mAutoTick )
    {
        SetNominal( mCfg.tick_us * 1e-6 * mCfg.sample_rate_hz );
        mLocked = true;
    }
}

double Decoder::TickUs() const
{
    return mLocked ? mNominal / mCfg.sample_rate_hz * 1e6 : 0.0;
}

void Decoder::SetNominal( double spt )
{
    mNominal = spt;
    mSyncLo = kSyncTicks * spt * ( 1.0 - kSyncTol );
    mSyncHi = kSyncTicks * spt * ( 1.0 + kSyncTol );
    mGap = kGlitchTicks * spt;
    mLowMin = kLowMinTicks * spt;
    mMsgSpt = spt;
    mInvMsgSpt = 1.0 / spt;
    mLastMsgSpt = spt;
}

void Decoder::OnFallingEdge( uint64_t fall, uint64_t rise )
{
    if( !mLocked )
    {
        Search( fall, rise );
        return;
    }
    Feed( fall, rise );
    // Auto tick: after an idle gap or a run of undecodable pulses, find the
    // tick again.  The search replays the edges it locks on, so the first
    // messages after a gap are not lost.
    if( mAutoTick && ( mSawGap || mEdgesSinceGood > kUnlockEdges ) )
    {
        Unlock();
        Search( fall, rise );
    }
}

// ── tick search ─────────────────────────────────────────────────────────────
// A message is a sync (56 ticks), at least three 12..27 tick pulses and maybe
// a pause pulse, then the next sync of about the same length.  Two such
// messages back to back, with the same pulse count, lock the tick; the
// buffered edges are then decoded from the first sync on.
void Decoder::Search( uint64_t fall, uint64_t rise )
{
    Edge raw = { fall, rise };
    mRawEdges.push_back( raw );
    if( mRawEdges.size() > 512 )
        mRawEdges.erase( mRawEdges.begin(), mRawEdges.begin() + 256 );

    // Glitch filter without a tick: every SENT pulse has the same low time.
    double typical_low = 0.0;
    if( mLowWidths.size() >= 5 )
    {
        std::vector<uint64_t> w( mLowWidths );
        std::nth_element( w.begin(), w.begin() + w.size() / 2, w.end() );
        typical_low = double( w[ w.size() / 2 ] );
    }
    if( rise > fall )
    {
        if( double( rise - fall ) < 0.4 * typical_low )
            return;  // low glitch
    }
    if( !mSearchEdges.empty() && double( fall - mSearchEdges.back().fall ) < 1.5 * typical_low )
        return;  // high glitch inside the low part
    if( rise > fall )
    {
        mLowWidths.push_back( rise - fall );
        if( mLowWidths.size() > 15 )
            mLowWidths.erase( mLowWidths.begin() );
    }

    Edge e = { fall, rise };
    mSearchEdges.push_back( e );
    const int n = int( mSearchEdges.size() ) - 1;
    if( n >= 5 )
    {
        const double x = double( mSearchEdges[ n ].fall - mSearchEdges[ n - 1 ].fall );
        for( int j = n - 4; j >= 1 && n - 1 - j <= kMaxData + 3; --j )
        {
            const double s = double( mSearchEdges[ j ].fall - mSearchEdges[ j - 1 ].fall );
            if( std::fabs( x - s ) > kSyncMatch * s )
                continue;
            const double spt = s / kSyncTicks;
            const double tick_us = spt / mCfg.sample_rate_hz * 1e6;
            if( spt < 1.0 || tick_us < kMinTickUs || tick_us > kMaxTickUs )
                continue;
            int nibbles = 0;
            bool ok = true;
            for( int i = j + 1; i <= n - 1; ++i )
            {
                const double tk = double( mSearchEdges[ i ].fall - mSearchEdges[ i - 1 ].fall ) / spt;
                if( tk >= kNibbleLo && tk < kNibbleHi )
                    ++nibbles;
                else if( !( i == n - 1 && tk >= kNibbleLo && tk <= kPauseMax ) )
                {
                    ok = false;
                    break;
                }
            }
            if( !ok || nibbles < 3 )
                continue;

            const int pulses = n - 1 - j;
            const uint64_t sync_end = mSearchBase + uint64_t( j );
            for( size_t k = 0; k < mMatches.size(); ++k )
            {
                const Match& m = mMatches[ k ];
                if( m.end_serial == sync_end && m.nibbles == pulses )
                {
                    // Decode everything seen so far with the tick found, so
                    // messages before the two that locked are kept as well.
                    Lock( ( m.sync + s + x ) / ( 3.0 * kSyncTicks ) );
                    std::vector<Edge> replay;
                    replay.swap( mRawEdges );
                    mSearchBase += mSearchEdges.size();
                    mSearchEdges.clear();
                    mMatches.clear();
                    for( size_t r = 0; r < replay.size(); ++r )
                        Feed( replay[ r ].fall, replay[ r ].rise );
                    return;
                }
            }
            Match m = { mSearchBase + uint64_t( n ), pulses, s, mSearchBase + uint64_t( j - 1 ) };
            mMatches.push_back( m );
        }
    }

    if( mSearchEdges.size() > kSearchKeep )
    {
        const size_t drop = mSearchEdges.size() - kSearchKeep / 2;
        mSearchEdges.erase( mSearchEdges.begin(), mSearchEdges.begin() + drop );
        mSearchBase += drop;
        std::vector<Match> keep;
        for( size_t k = 0; k < mMatches.size(); ++k )
            if( mMatches[ k ].sync_start_serial >= mSearchBase )
                keep.push_back( mMatches[ k ] );
        mMatches.swap( keep );
    }
}

void Decoder::Lock( double spt )
{
    mLocked = true;
    SetNominal( spt );
    mState = WaitSync;
    mHavePrev = false;
    mEdges.clear();
    mValues.clear();
    mAfterMessage = false;
    mSawGap = false;
    mEdgesSinceGood = 0;
}

void Decoder::Unlock()
{
    FlushPending();
    mLocked = false;
    mState = WaitSync;
    mHavePrev = false;
    mEdges.clear();
    mValues.clear();
    mAfterMessage = false;
    mNibbleLock = 0;
    mLockDoubt = 0;
    mZeroPauseRun = 0;
    mSawGap = false;
    mEdgesSinceGood = 0;
    mSearchBase += mSearchEdges.size();
    mSearchEdges.clear();
    mMatches.clear();
    mRawEdges.clear();
    mLowWidths.clear();
}

// ── decoding with a known tick ──────────────────────────────────────────────
void Decoder::Feed( uint64_t fall, uint64_t rise )
{
    if( rise > fall && double( rise - fall ) < mLowMin )
        return;  // low glitch
    if( !mHavePrev )
    {
        mPrev = fall;
        mHavePrev = true;
        return;
    }
    if( fall <= mPrev )
        return;
    const double dt = double( fall - mPrev );
    if( dt < mGap )
        return;  // high glitch inside the low part: keep the first edge
    const uint64_t prev = mPrev;
    const uint64_t t = fall;
    mPrev = fall;
    mSawGap = dt > kPauseMax * mMsgSpt;
    if( mEdgesSinceGood < 0xFFFFFFFFu )
        ++mEdgesSinceGood;

    if( mState == InMessage )
    {
        const double ticks = dt * mInvMsgSpt;
        if( ticks >= kNibbleLo && ticks < kNibbleHi )
        {
            mValues.push_back( uint8_t( int( ticks + 0.5 ) - 12 ) );
            mEdges.push_back( t );
            const int count = int( mValues.size() );
            if( !mAutoNibbles )
            {
                if( count == mCfg.data_nibbles + 2 )
                    Finish( mCfg.data_nibbles );
            }
            else if( mNibbleLock > 0 && count == mNibbleLock + 2 && CrcOk( mNibbleLock ) )
                Finish( mNibbleLock );
            else if( count > kMaxData + 3 )
                Abort( t, 0, false, ErrorReason::TooManyNibbles, 0.0 );
            return;
        }
        if( dt >= mSyncLo && dt <= mSyncHi )
        {
            if( !mValues.empty() )
            {
                if( mAutoNibbles )
                {
                    Decide( true, prev, t, dt );
                    return;
                }
                Abort( prev, 0, false, ErrorReason::CutBySync, 0.0 );
            }
            else if( mAfterMessage )
            {
                // the "sync" that opened this message was a pause pulse
                EmitPause( mEdges[ 0 ], mEdges[ 1 ], mLastMsgSpt );
            }
            StartMessage( prev, t, dt, false );
            return;
        }
        if( mAutoNibbles && ticks >= kNibbleLo )
        {
            Decide( false, prev, t, dt );  // pause pulse or idle after the CRC
            return;
        }
        if( dt > mSyncHi )
            Abort( prev, 0, false, ErrorReason::NoEdge, ticks );
        else
            Abort( prev, t, true, ErrorReason::BadInterval, ticks );
        return;
    }

    if( dt >= mSyncLo && dt <= mSyncHi )
    {
        StartMessage( prev, t, dt, mState == AfterMessage );
        return;
    }
    if( mState == AfterMessage )
    {
        mState = WaitSync;
        EmitPause( prev, t, mLastMsgSpt );
    }
}

void Decoder::StartMessage( uint64_t start, uint64_t end, double dt, bool after_message )
{
    mMsgSpt = dt / kSyncTicks;
    mInvMsgSpt = 1.0 / mMsgSpt;
    mGap = kGlitchTicks * mMsgSpt;
    mLowMin = kLowMinTicks * mMsgSpt;
    mEdges.clear();
    mEdges.push_back( start );
    mEdges.push_back( end );
    mValues.clear();
    mState = InMessage;
    mAfterMessage = after_message;
}

bool Decoder::CrcOk( int n_data ) const
{
    if( n_data < 1 || int( mValues.size() ) < n_data + 2 )
        return false;
    return Crc4( mValues[ 0 ], &mValues[ 1 ], n_data, mCfg.crc_with_status, mCfg.crc_type ) == mValues[ n_data + 1 ];
}

void Decoder::Finish( int n_data )
{
    EmitMessage( mEdges, mValues, mMsgSpt, n_data );
    FinishState();
}

void Decoder::EmitMessage( const std::vector<uint64_t>& edges, const std::vector<uint8_t>& values, double spt, int n_data )
{
    const int total = n_data + 2;
    Frame s;
    s.has_summary = true;
    s.status = values[ 0 ];
    s.n_data = uint8_t( n_data );
    std::memcpy( s.data, &values[ 1 ], size_t( n_data ) );
    s.crc = values[ n_data + 1 ];
    s.crc_calc = Crc4( s.status, s.data, n_data, mCfg.crc_with_status, mCfg.crc_type );
    s.tick_us = spt / mCfg.sample_rate_hz * 1e6;
    if( mCfg.show_nibbles )
        EmitNibbles( edges, values, spt, total, &s, ErrorReason::None, 0.0 );
    else
    {
        s.kind = s.crc == s.crc_calc ? FrameKind::Message : FrameKind::CrcError;
        s.start = edges[ 0 ];
        s.end = edges[ total + 1 ];  // end of the CRC nibble
        Out( s );
    }
}

void Decoder::Out( const Frame& frame )
{
    if( mPending )
        FlushPending();
    mSink->OnFrame( frame );
}

// The held message goes out with the count known by now: the locked one if it
// fits, else as a message followed by a 12-tick pause.
void Decoder::FlushPending()
{
    if( !mPending )
        return;
    mPending = false;
    const int k = int( mPendingValues.size() );
    const int n = ( mNibbleLock == mPendingC1 || mNibbleLock == mPendingC2 ) ? mNibbleLock : mPendingC2;
    EmitMessage( mPendingEdges, mPendingValues, mPendingSpt, n );
    if( n == k - 3 )
        EmitPause( mPendingEdges[ n + 3 ], mPendingEdges[ n + 4 ], mPendingSpt );
}

void Decoder::FinishState()
{
    mState = AfterMessage;
    mLastMsgSpt = mMsgSpt;
    mEdgesSinceGood = 0;
    if( mAutoTick )
    {
        // follow slow drift of the transmitter clock
        mNominal = mMsgSpt;
        mSyncLo = kSyncTicks * mMsgSpt * ( 1.0 - kSyncTol );
        mSyncHi = kSyncTicks * mMsgSpt * ( 1.0 + kSyncTol );
    }
}

// Auto nibble count: the message ended at a pulse that is not a nibble.  The
// pulses since the sync are status, data and CRC, plus a pause pulse if one
// was 12..27 ticks long.  The CRC decides which, and a count confirmed by a
// unique CRC match is used from then on (until the other count matches
// instead three messages in a row).
//
// A 12-tick pause has the value 0, and with the J2716 CRC a message followed
// by a 0 nibble also checks out as one more data nibble with CRC 0.  Both
// counts match then; a last nibble of 0 is taken as that pause.
void Decoder::Decide( bool by_sync, uint64_t prev, uint64_t t, double dt )
{
    const int k = int( mValues.size() );
    const int c1 = k - 2;
    const int c2 = by_sync ? k - 3 : -1;
    const bool c1ok = c1 >= 1 && c1 <= kMaxData;
    const bool c2ok = c2 >= 1 && c2 <= kMaxData;
    const bool v1 = c1ok && CrcOk( c1 );
    const bool v2 = c2ok && CrcOk( c2 );
    const bool lock1 = mNibbleLock > 0 && c1ok && c1 == mNibbleLock;
    const bool lock2 = mNibbleLock > 0 && c2ok && c2 == mNibbleLock;
    int n = -1;
    if( lock1 || lock2 )
    {
        n = mNibbleLock;
        const bool lock_ok = lock1 ? v1 : v2;
        const bool other_ok = lock1 ? v2 : v1;
        if( lock_ok || !other_ok )
            mLockDoubt = 0;
        else if( ++mLockDoubt >= 3 )
        {
            n = mNibbleLock = lock1 ? c2 : c1;
            mLockDoubt = 0;
        }
    }
    else if( v1 != v2 )
    {
        n = mNibbleLock = v1 ? c1 : c2;
        mLockDoubt = 0;
        mZeroPauseRun = 0;
    }
    else if( v1 && v2 && mValues[ k - 1 ] == 0 && mCfg.crc_type != CrcType::Legacy2008 )
    {
        n = c2;  // 12-tick pause after a good CRC, unless the next message says otherwise
        if( ++mZeroPauseRun >= 2 )
            mNibbleLock = c2;
        else
        {
            FlushPending();
            mPending = true;
            mPendingEdges = mEdges;
            mPendingValues = mValues;
            mPendingSpt = mMsgSpt;
            mPendingC1 = c1;
            mPendingC2 = c2;
            FinishState();
            StartMessage( prev, t, dt, true );
            return;
        }
    }
    else if( c1ok )
        n = c1;  // no CRC help: assume no pause pulse
    else if( c2ok )
        n = c2;

    if( n < 0 )
        Abort( prev, 0, false, k < 3 ? ErrorReason::TooFewNibbles : ErrorReason::TooManyNibbles, double( k ) );
    else
    {
        Finish( n );
        if( n == k - 3 )
            EmitPause( mEdges[ n + 3 ], mEdges[ n + 4 ], mMsgSpt );  // pulse after the CRC
    }

    if( by_sync )
        StartMessage( prev, t, dt, n >= 0 );
    else
    {
        mState = WaitSync;
        if( n >= 0 )
            EmitPause( prev, t, mLastMsgSpt );
    }
}

void Decoder::Abort( uint64_t prev, uint64_t bad_end, bool has_bad_end, ErrorReason reason, double value )
{
    if( mCfg.show_nibbles )
    {
        if( has_bad_end )
        {
            EmitNibbles( mEdges, mValues, mMsgSpt, int( mValues.size() ), nullptr, ErrorReason::None, 0.0 );
            Frame f;
            f.kind = FrameKind::Error;
            f.start = prev;
            f.end = bad_end;
            f.reason = reason;
            f.reason_value = value;
            Out( f );
        }
        else
            EmitNibbles( mEdges, mValues, mMsgSpt, int( mValues.size() ), nullptr, reason, value );
    }
    else
    {
        Frame f;
        f.kind = FrameKind::Error;
        f.start = mEdges[ 0 ];
        f.end = has_bad_end ? bad_end : prev;
        f.reason = reason;
        f.reason_value = value;
        if( f.end > f.start )
            Out( f );
    }
    mState = WaitSync;
    mValues.clear();
}

// Nibble view: sync frame, then one frame per pulse.  With a summary the last
// pulse is the CRC and the sync frame carries the whole message.  `reason`
// marks the last frame as an error.
void Decoder::EmitNibbles( const std::vector<uint64_t>& edges, const std::vector<uint8_t>& values, double spt, int count,
                           const Frame* summary, ErrorReason reason, double value )
{
    Frame f;
    if( summary )
        f = *summary;
    f.kind = FrameKind::Sync;
    f.has_summary = summary != nullptr;
    f.tick_us = spt / mCfg.sample_rate_hz * 1e6;
    f.start = edges[ 0 ];
    f.end = edges[ 1 ];
    for( int i = 1; i <= count; ++i )
    {
        Out( f );
        Frame g;
        g.kind = FrameKind::Nibble;
        g.start = edges[ i ];
        g.end = edges[ i + 1 ];
        g.value = values[ i - 1 ];
        if( i == 1 )
            g.field = kFieldStatus;
        else if( summary && i == count )
        {
            g.field = kFieldCrc;
            g.crc_calc = summary->crc_calc;
            if( summary->crc != summary->crc_calc )
                g.kind = FrameKind::BadCrc;
        }
        else
            g.field = uint8_t( i - 1 );
        f = g;
    }
    f.reason = reason;
    f.reason_value = value;
    Out( f );
}

void Decoder::EmitPause( uint64_t start, uint64_t end, double spt )
{
    if( !mCfg.show_nibbles || end <= start )
        return;
    const double ticks = double( end - start ) / spt;
    if( ticks > kPauseMax )
        return;
    Frame f;
    f.kind = FrameKind::Pause;
    f.start = start;
    f.end = end;
    f.pause_ticks = uint32_t( ticks + 0.5 );
    Out( f );
}

}  // namespace sent
