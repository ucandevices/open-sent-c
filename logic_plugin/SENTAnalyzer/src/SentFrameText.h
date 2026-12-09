// Packing of sent::Frame into a Saleae Frame (mData1/mData2/mType/mFlags) and
// the text shown for it in bubbles, the data table search and exports.
#ifndef SENT_FRAME_TEXT_H
#define SENT_FRAME_TEXT_H

#include <AnalyzerResults.h>

#include <string>
#include <vector>

#include "SentDecoder.h"

namespace sent
{
// mData1: data (packed, first nibble most significant), status, crc, crc_calc,
//         n_data, field, value, has_summary
// mData2: tick in ps, pause ticks or 10 x error value, error reason
::Frame Pack( const Frame& f );
Frame Unpack( const ::Frame& f );

uint32_t DataValue( const Frame& f );         // data nibbles as one number
std::string FieldName( uint8_t field );        // "S", "D1".."D8", "CRC"
std::string ReasonText( const Frame& f );      // "" when no error
std::string DataText( const Frame& f, DisplayBase base );
std::string NibbleText( unsigned value, DisplayBase base );
const char* TypeName( FrameKind kind );        // FrameV2 type

// Bubble strings, shortest first.
std::vector<std::string> BubbleTexts( const Frame& f, DisplayBase base );
}  // namespace sent

#endif  // SENT_FRAME_TEXT_H
