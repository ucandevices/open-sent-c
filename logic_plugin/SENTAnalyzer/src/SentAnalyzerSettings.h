#ifndef SENT_ANALYZER_SETTINGS_H
#define SENT_ANALYZER_SETTINGS_H

#include <AnalyzerSettings.h>
#include <AnalyzerTypes.h>

#include "SentDecoder.h"

class SentAnalyzerSettings : public AnalyzerSettings
{
  public:
    SentAnalyzerSettings();
    virtual ~SentAnalyzerSettings();

    virtual bool SetSettingsFromInterfaces();
    void UpdateInterfacesFromSettings();
    virtual void LoadSettings( const char* settings );
    virtual const char* SaveSettings();

    sent::Config DecoderConfig( U32 sample_rate_hz ) const;
    double SimulationTickUs() const;  // tick used for simulated data
    int SimulationNibbles() const;    // data nibbles used for simulated data

    Channel mInputChannel;
    double mTickUs;    // 0: auto
    U32 mDataNibbles;  // 0: auto
    U32 mCrcCovers;    // 1: status and data, 0: data only
    U32 mCrcType;      // sent::CrcType
    U32 mShow;         // 0: messages, 1: messages and nibbles

  protected:
    AnalyzerSettingInterfaceChannel mInputChannelInterface;
    AnalyzerSettingInterfaceNumberList mTickInterface;
    AnalyzerSettingInterfaceNumberList mNibblesInterface;
    AnalyzerSettingInterfaceNumberList mCrcCoversInterface;
    AnalyzerSettingInterfaceNumberList mCrcTypeInterface;
    AnalyzerSettingInterfaceNumberList mShowInterface;
};

#endif  // SENT_ANALYZER_SETTINGS_H
