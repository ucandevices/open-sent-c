// SENT (SAE J2716) decoder core for the Logic 2 low level analyzer.
//
// No Saleae SDK dependency: it is fed falling-edge sample numbers and hands
// finished frames to a FrameSink, so the same code runs in the analyzer DLL
// and in the stand-alone test program (test/sent_decode_cli.cpp).
//
// Frames come out in time order and never overlap: each frame is
// [start, end) in samples and the next one starts at or after `end`.
#ifndef SENT_DECODER_H
#define SENT_DECODER_H

#include <cstdint>
#include <vector>

namespace sent
{
enum class CrcType : uint8_t
{
    Seed3 = 0,      // J2716 APR2016 recommended (seed 0101 + trailing zero nibble)
    Seed5 = 1,      // seed 5 in the same register form, a field variant
    Legacy2008 = 2  // J2716 FEB2008 and older: seed 0101, no trailing zero nibble
};

// CRC-4 (polynomial 0x0D) over the status nibble (optional) and data nibbles.
uint8_t Crc4( uint8_t status, const uint8_t* data, int n_data, bool with_status, CrcType type );

struct Config
{
    double sample_rate_hz = 24e6;
    double tick_us = 0.0;   // 0: measure the tick from the signal
    int data_nibbles = 0;   // 0: count the nibbles of each message
    bool crc_with_status = true;
    CrcType crc_type = CrcType::Seed3;
    bool show_nibbles = false;  // false: one frame per message
};

enum class FrameKind : uint8_t
{
    Message = 1,  // whole message, CRC good
    CrcError,     // whole message, CRC bad
    Error,        // bad timing / message cut short
    Sync,         // nibble view: sync pulse, carries the message summary
    Nibble,       // nibble view: status, data or CRC nibble
    BadCrc,       // nibble view: CRC nibble that does not match
    Pause         // nibble view: pause pulse
};

enum class ErrorReason : uint8_t
{
    None = 0,
    BadInterval,     // pulse that is no nibble, sync or pause (value: ticks)
    NoEdge,          // pulse longer than a sync inside a message (value: ticks)
    CutBySync,       // sync before the message was complete
    TooManyNibbles,  // more than 8 data nibbles
    TooFewNibbles    // fewer than status + 1 data + CRC (value: nibbles)
};

enum : uint8_t
{
    kFieldStatus = 0,  // data nibbles are 1..n
    kFieldCrc = 0xFF
};

struct Frame
{
    FrameKind kind = FrameKind::Message;
    uint64_t start = 0;
    uint64_t end = 0;  // exclusive

    // Message, CrcError, Sync (nibble view; has_summary)
    bool has_summary = false;
    uint8_t status = 0;
    uint8_t crc = 0;
    uint8_t crc_calc = 0;
    uint8_t n_data = 0;
    uint8_t data[ 8 ] = {};
    double tick_us = 0.0;

    // Nibble, BadCrc
    uint8_t field = 0;
    uint8_t value = 0;

    // Pause
    uint32_t pause_ticks = 0;

    // Error, or an error attached to the last nibble frame
    ErrorReason reason = ErrorReason::None;
    double reason_value = 0.0;
};

class FrameSink
{
  public:
    virtual ~FrameSink()
    {
    }
    virtual void OnFrame( const Frame& frame ) = 0;
};

class Decoder
{
  public:
    Decoder( const Config& config, FrameSink* sink );

    // fall: sample of a falling edge.  rise: sample of the rising edge after
    // it (pass fall if unknown); used to drop glitches.
    void OnFallingEdge( uint64_t fall, uint64_t rise );

    // Tick the decoder is locked to, in us (0 while it is still searching).
    double TickUs() const;

  private:
    struct Edge
    {
        uint64_t fall;
        uint64_t rise;
    };
    struct Match
    {
        uint64_t end_serial;  // serial of the edge that closes the second sync
        int nibbles;          // pulses between the two syncs
        double sync;          // length of the first sync, samples
        uint64_t sync_start_serial;
    };
    enum State
    {
        WaitSync,
        InMessage,
        AfterMessage
    };

    // tick search (auto tick)
    void Search( uint64_t fall, uint64_t rise );
    void Lock( double samples_per_tick );
    void Unlock();

    // message decoding with a known tick
    void Feed( uint64_t fall, uint64_t rise );
    void SetNominal( double samples_per_tick );
    void StartMessage( uint64_t start, uint64_t end, double dt, bool after_message );
    void Finish( int n_data );
    void FinishState();
    void Out( const Frame& frame );
    void FlushPending();
    void EmitMessage( const std::vector<uint64_t>& edges, const std::vector<uint8_t>& values, double spt, int n_data );
    void Decide( bool by_sync, uint64_t prev, uint64_t t, double dt );
    void Abort( uint64_t prev, uint64_t bad_end, bool has_bad_end, ErrorReason reason, double value );
    void EmitNibbles( const std::vector<uint64_t>& edges, const std::vector<uint8_t>& values, double spt, int count,
                      const Frame* summary, ErrorReason reason, double value );
    bool CrcOk( int n_data ) const;
    void EmitPause( uint64_t start, uint64_t end, double samples_per_tick );

    Config mCfg;
    FrameSink* mSink;
    const bool mAutoTick;
    const bool mAutoNibbles;

    // search state
    bool mLocked;
    std::vector<Edge> mSearchEdges;
    uint64_t mSearchBase;  // serial of mSearchEdges[0]
    std::vector<Match> mMatches;
    std::vector<uint64_t> mLowWidths;  // recent low pulse widths, for the glitch filter
    std::vector<Edge> mRawEdges;       // every edge since the search started, replayed on lock

    // decoder state
    double mNominal;  // samples per tick used for the sync window
    double mSyncLo, mSyncHi, mGap, mLowMin;
    State mState;
    bool mHavePrev;
    uint64_t mPrev;
    std::vector<uint64_t> mEdges;  // sync start, sync end, end of each nibble
    std::vector<uint8_t> mValues;
    double mMsgSpt;      // samples per tick measured from this message's sync
    double mLastMsgSpt;  // ... from the last finished message
    double mInvMsgSpt;
    bool mAfterMessage;  // this message's sync came right after a message
    int mNibbleLock;     // auto nibbles: count confirmed by a unique CRC match
    bool mSawGap;        // last pulse was longer than any SENT pulse
    int mLockDoubt;      // messages in a row where only the other count matched the CRC
    int mZeroPauseRun;   // messages in a row that ended in a 12-tick pause after a good CRC
    uint32_t mEdgesSinceGood;

    // auto nibbles: a message whose nibble count the CRC could not decide
    // waits for the next message (frames go out in time order)
    bool mPending;
    std::vector<uint64_t> mPendingEdges;
    std::vector<uint8_t> mPendingValues;
    double mPendingSpt;
    int mPendingC1, mPendingC2;
};

// Pulse lengths in ticks for one message (sync, status, data..., CRC).
std::vector<int> MessageTicks( uint8_t status, const uint8_t* data, int n_data, uint8_t crc );

}  // namespace sent

#endif  // SENT_DECODER_H
