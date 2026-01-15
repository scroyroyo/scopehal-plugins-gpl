/***********************************************************************************************************************
*                                                                                                                      *
* libscopehal                                                                                                          *
*                                                                                                                      *
* Copyright (c) 2012-2025 Andrew D. Zonenberg and contributors                                                         *
* All rights reserved.                                                                                                 *
*                                                                                                                      *
* Redistribution and use in source and binary forms, with or without modification, are permitted provided that the     *
* following conditions are met:                                                                                        *
*                                                                                                                      *
*    * Redistributions of source code must retain the above copyright notice, this list of conditions, and the         *
*      following disclaimer.                                                                                           *
*                                                                                                                      *
*    * Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the       *
*      following disclaimer in the documentation and/or other materials provided with the distribution.                *
*                                                                                                                      *
*    * Neither the name of the author nor the names of any contributors may be used to endorse or promote products     *
*      derived from this software without specific prior written permission.                                           *
*                                                                                                                      *
* THIS SOFTWARE IS PROVIDED BY THE AUTHORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED   *
* TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL *
* THE AUTHORS BE HELD LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES        *
* (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR       *
* BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT *
* (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE       *
* POSSIBILITY OF SUCH DAMAGE.                                                                                          *
*                                                                                                                      *
***********************************************************************************************************************/

/**
	@file
	@author Claude Code / User Contribution
	@brief Implementation of LeCroyLT264Oscilloscope

	@ingroup scopedrivers
 */

#include "scopehal.h"
#include "LeCroyLT264Oscilloscope.h"
#include "EdgeTrigger.h"
#include <thread>
#include <chrono>

using namespace std;

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Construction / destruction

/**
	@brief Initialize the driver

	@param transport	SCPITransport for communicating with the scope (serial/GPIB)
 */
LeCroyLT264Oscilloscope::LeCroyLT264Oscilloscope(SCPITransport* transport)
	: SCPIDevice(transport)
	, SCPIInstrument(transport)
	, m_analogChannelCount(4)
	, m_extTrigChannel(nullptr)
	, m_triggerArmed(false)
	, m_triggerOneShot(false)
	, m_sampleRate(0)
	, m_memoryDepth(0)
	, m_triggerOffset(0)
	, m_interleaving(false)
{
	//Configure communication format
	//Use WORD (16-bit) binary format - keep default big-endian byte order
	m_transport->SendCommandQueued("COMM_FORMAT DEF9,WORD,BIN");
	m_transport->FlushCommandQueue();

	IdentifyHardware();
	DetectAnalogChannels();

	//Short headers for cleaner responses
	m_transport->SendCommandQueued("CHDR OFF");
	m_transport->FlushCommandQueue();
}

LeCroyLT264Oscilloscope::~LeCroyLT264Oscilloscope()
{
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Device information

string LeCroyLT264Oscilloscope::GetDriverNameInternal()
{
	return "lecroy_lt264";
}

string LeCroyLT264Oscilloscope::IDPing()
{
	return m_transport->SendCommandQueuedWithReply("*IDN?");
}

void LeCroyLT264Oscilloscope::IdentifyHardware()
{
	//Query the scope's identity
	string reply = m_transport->SendCommandQueuedWithReply("*IDN?");

	//Format is typically: LECROY,LT264,SERIAL,FIRMWARE
	char vendor[128] = "";
	char model[128] = "";
	char serial[128] = "";
	char version[128] = "";

	if(4 == sscanf(reply.c_str(), "%127[^,],%127[^,],%127[^,],%127s", vendor, model, serial, version))
	{
		m_vendor = vendor;
		m_model = model;
		m_serial = serial;
		m_fwVersion = version;
	}
	else
	{
		//Fallback if parsing fails
		m_vendor = "LeCroy";
		m_model = "LT264";
		m_serial = "Unknown";
		m_fwVersion = "Unknown";

		LogWarning("Could not parse IDN response: %s\n", reply.c_str());
	}
}

void LeCroyLT264Oscilloscope::DetectAnalogChannels()
{
	//LT264 has 4 analog channels
	m_analogChannelCount = 4;

	//Standard oscilloscope colors
	static const char* colors[4] = { "#ffff00", "#ff6abc", "#00ffff", "#00c100" };

	for(unsigned int i = 0; i < m_analogChannelCount; i++)
	{
		//Create channel with standard naming (C1, C2, C3, C4 for LeCroy convention)
		string name = string("C") + to_string(i + 1);

		auto chan = new OscilloscopeChannel(
			this,
			name,
			colors[i],
			Unit(Unit::UNIT_FS),
			Unit(Unit::UNIT_VOLTS),
			Stream::STREAM_TYPE_ANALOG,
			i);

		m_channels.push_back(chan);

		//Don't pre-populate cache - let getter functions query the scope
		//for actual current values on first access
	}

	//Create external trigger channel
	m_extTrigChannel = new OscilloscopeChannel(
		this,
		"EX",
		"#808080",
		Unit(Unit::UNIT_FS),
		Unit(Unit::UNIT_VOLTS),
		Stream::STREAM_TYPE_TRIGGER,
		m_analogChannelCount);
	m_channels.push_back(m_extTrigChannel);
}

string LeCroyLT264Oscilloscope::GetName() const
{
	return m_model;
}

string LeCroyLT264Oscilloscope::GetVendor() const
{
	return m_vendor;
}

string LeCroyLT264Oscilloscope::GetSerial() const
{
	return m_serial;
}

unsigned int LeCroyLT264Oscilloscope::GetInstrumentTypes() const
{
	return INST_OSCILLOSCOPE;
}

uint32_t LeCroyLT264Oscilloscope::GetInstrumentTypesForChannel(size_t i) const
{
	if(i < m_analogChannelCount)
		return Instrument::INST_OSCILLOSCOPE;
	return 0;
}

void LeCroyLT264Oscilloscope::FlushConfigCache()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	m_channelsEnabled.clear();
	m_channelVoltageRanges.clear();
	m_channelOffsets.clear();
	m_channelCouplings.clear();
	m_channelAttenuations.clear();
	m_channelBandwidthLimits.clear();
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Channel configuration

bool LeCroyLT264Oscilloscope::IsChannelEnabled(size_t i)
{
	//External trigger and other non-analog channels are always "enabled"
	if(i >= m_analogChannelCount)
		return true;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//Check cache first
	if(m_channelsEnabled.find(i) != m_channelsEnabled.end())
		return m_channelsEnabled[i];

	//Query channel trace state
	string cmd = "C" + to_string(i + 1) + ":TRA?";
	string reply = m_transport->SendCommandQueuedWithReply(cmd);

	//Response should contain ON or OFF
	bool enabled = (reply.find("ON") != string::npos);
	m_channelsEnabled[i] = enabled;

	return enabled;
}

void LeCroyLT264Oscilloscope::EnableChannel(size_t i)
{
	//Can't enable/disable external trigger
	if(i >= m_analogChannelCount)
		return;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	m_transport->SendCommandQueued("C" + to_string(i + 1) + ":TRA ON");
	m_channelsEnabled[i] = true;
}

void LeCroyLT264Oscilloscope::DisableChannel(size_t i)
{
	//Can't enable/disable external trigger
	if(i >= m_analogChannelCount)
		return;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	m_transport->SendCommandQueued("C" + to_string(i + 1) + ":TRA OFF");
	m_channelsEnabled[i] = false;
}

OscilloscopeChannel::CouplingType LeCroyLT264Oscilloscope::GetChannelCoupling(size_t i)
{
	//External trigger doesn't have coupling settings
	if(i >= m_analogChannelCount)
		return OscilloscopeChannel::COUPLE_DC_1M;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	if(m_channelCouplings.find(i) != m_channelCouplings.end())
		return m_channelCouplings[i];

	//Query coupling from scope - CPL is short form of COUPLING
	string cmd = "C" + to_string(i + 1) + ":CPL?";
	string reply = m_transport->SendCommandQueuedWithReply(cmd);

	OscilloscopeChannel::CouplingType coupling = OscilloscopeChannel::COUPLE_DC_1M;

	//Response format: D1M, A1M, D50, GND
	if(reply.find("D1M") != string::npos)
		coupling = OscilloscopeChannel::COUPLE_DC_1M;
	else if(reply.find("A1M") != string::npos)
		coupling = OscilloscopeChannel::COUPLE_AC_1M;
	else if(reply.find("D50") != string::npos)
		coupling = OscilloscopeChannel::COUPLE_DC_50;
	else if(reply.find("GND") != string::npos)
		coupling = OscilloscopeChannel::COUPLE_GND;

	m_channelCouplings[i] = coupling;
	return coupling;
}

void LeCroyLT264Oscilloscope::SetChannelCoupling(size_t i, OscilloscopeChannel::CouplingType type)
{
	if(i >= m_analogChannelCount)
		return;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//Map coupling type to LeCroy string: D1M, A1M, D50, GND
	string cplStr;
	switch(type)
	{
		case OscilloscopeChannel::COUPLE_DC_1M:
			cplStr = "D1M";
			break;
		case OscilloscopeChannel::COUPLE_AC_1M:
			cplStr = "A1M";
			break;
		case OscilloscopeChannel::COUPLE_DC_50:
			cplStr = "D50";
			break;
		case OscilloscopeChannel::COUPLE_GND:
			cplStr = "GND";
			break;
		default:
			cplStr = "D1M";
			break;
	}

	//CPL is short form of COUPLING
	m_transport->SendCommandQueued("C" + to_string(i + 1) + ":CPL " + cplStr);
	m_channelCouplings[i] = type;
}

vector<OscilloscopeChannel::CouplingType> LeCroyLT264Oscilloscope::GetAvailableCouplings(size_t /*i*/)
{
	vector<OscilloscopeChannel::CouplingType> ret;
	ret.push_back(OscilloscopeChannel::COUPLE_DC_1M);
	ret.push_back(OscilloscopeChannel::COUPLE_AC_1M);
	ret.push_back(OscilloscopeChannel::COUPLE_DC_50);
	ret.push_back(OscilloscopeChannel::COUPLE_GND);
	return ret;
}

double LeCroyLT264Oscilloscope::GetChannelAttenuation(size_t i)
{
	if(i >= m_analogChannelCount)
		return 1.0;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	if(m_channelAttenuations.find(i) != m_channelAttenuations.end())
		return m_channelAttenuations[i];

	//Query probe attenuation
	string cmd = "C" + to_string(i + 1) + ":ATTN?";
	string reply = m_transport->SendCommandQueuedWithReply(cmd);

	double atten = atof(reply.c_str());
	if(atten == 0)
		atten = 1.0;

	m_channelAttenuations[i] = atten;
	return atten;
}

void LeCroyLT264Oscilloscope::SetChannelAttenuation(size_t i, double atten)
{
	if(i >= m_analogChannelCount)
		return;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	char cmd[128];
	snprintf(cmd, sizeof(cmd), "C%zu:ATTN %.0f", i + 1, atten);
	m_transport->SendCommandQueued(cmd);

	m_channelAttenuations[i] = atten;
}

unsigned int LeCroyLT264Oscilloscope::GetChannelBandwidthLimit(size_t i)
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	if(m_channelBandwidthLimits.find(i) != m_channelBandwidthLimits.end())
		return m_channelBandwidthLimits[i];

	//Query bandwidth limit - BWL is short for BANDWIDTH_LIMIT
	string reply = m_transport->SendCommandQueuedWithReply("BWL?");

	unsigned int limit = 0;
	if(reply.find("200MHZ") != string::npos)
		limit = 200;
	else if(reply.find("ON") != string::npos)
		limit = 20;  //Default BWL frequency
	//OFF means full bandwidth (0)

	m_channelBandwidthLimits[i] = limit;
	return limit;
}

void LeCroyLT264Oscilloscope::SetChannelBandwidthLimit(size_t i, unsigned int limit_mhz)
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//BWL syntax: BWL {OFF, ON, 200MHZ}
	//Can also be per-channel: BWL C1,ON,C2,OFF,...
	if(limit_mhz == 0)
		m_transport->SendCommandQueued("BWL OFF");
	else if(limit_mhz >= 200)
		m_transport->SendCommandQueued("BWL 200MHZ");
	else
		m_transport->SendCommandQueued("BWL ON");

	m_channelBandwidthLimits[i] = limit_mhz;
}

float LeCroyLT264Oscilloscope::GetChannelVoltageRange(size_t i, size_t /*stream*/)
{
	if(i >= m_analogChannelCount)
		return 1.0f;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	if(m_channelVoltageRanges.find(i) != m_channelVoltageRanges.end())
		return m_channelVoltageRanges[i];

	//Query voltage scale - returns volts per division
	string cmd = "C" + to_string(i + 1) + ":VDIV?";
	string reply = m_transport->SendCommandQueuedWithReply(cmd);

	float vdiv = atof(reply.c_str());
	if(vdiv == 0)
		vdiv = 0.125f;  //Default 125mV/div

	//Range = VDIV * 8 (8 divisions on screen)
	float range = vdiv * 8.0f;
	m_channelVoltageRanges[i] = range;

	return range;
}

void LeCroyLT264Oscilloscope::SetChannelVoltageRange(size_t i, size_t /*stream*/, float range)
{
	if(i >= m_analogChannelCount)
		return;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//Convert range to volts per division (8 divisions)
	float vdiv = range / 8.0f;

	//Send the V/div value - scope will use variable mode for fine adjustments
	char cmd[128];
	snprintf(cmd, sizeof(cmd), "C%zu:VDIV %.4fV", i + 1, vdiv);
	m_transport->SendCommandQueued(cmd);

	m_channelVoltageRanges[i] = range;
}

OscilloscopeChannel* LeCroyLT264Oscilloscope::GetExternalTrigger()
{
	return m_extTrigChannel;
}

float LeCroyLT264Oscilloscope::GetChannelOffset(size_t i, size_t /*stream*/)
{
	if(i >= m_analogChannelCount)
		return 0.0f;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	if(m_channelOffsets.find(i) != m_channelOffsets.end())
		return m_channelOffsets[i];

	//Query offset
	string cmd = "C" + to_string(i + 1) + ":OFST?";
	string reply = m_transport->SendCommandQueuedWithReply(cmd);

	float offset = atof(reply.c_str());
	m_channelOffsets[i] = offset;

	return offset;
}

void LeCroyLT264Oscilloscope::SetChannelOffset(size_t i, size_t /*stream*/, float offset)
{
	if(i >= m_analogChannelCount)
		return;

	lock_guard<recursive_mutex> lock(m_cacheMutex);

	char cmd[128];
	snprintf(cmd, sizeof(cmd), "C%zu:OFST %.4fV", i + 1, offset);
	m_transport->SendCommandQueued(cmd);

	m_channelOffsets[i] = offset;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Triggering

Oscilloscope::TriggerMode LeCroyLT264Oscilloscope::PollTrigger()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//Query internal state register for trigger status
	string inrReply = m_transport->SendCommandQueuedWithReply("INR?");

	//Response format is "INR <value>" - skip past "INR " prefix
	int inr = 0;
	size_t spacePos = inrReply.find(' ');
	if(spacePos != string::npos)
		inr = atoi(inrReply.c_str() + spacePos + 1);
	else
		inr = atoi(inrReply.c_str());

	//INR bit 0 (value 1) indicates new signal acquired
	if(inr & 1)
	{
		//Only mark as disarmed if this was a one-shot trigger
		if(m_triggerOneShot)
			m_triggerArmed = false;

		return TRIGGER_MODE_TRIGGERED;
	}

	if(m_triggerArmed)
		return TRIGGER_MODE_RUN;

	return TRIGGER_MODE_STOP;
}

bool LeCroyLT264Oscilloscope::AcquireData()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	m_transport->FlushCommandQueue();
	ChannelsDownloadStarted();

	SequenceSet s;

	//Find first enabled channel to get timing info
	string wavedesc;
	size_t firstEnabledChannel = 0;
	bool foundEnabled = false;

	for(size_t i = 0; i < m_analogChannelCount; i++)
	{
		if(IsChannelEnabled(i))
		{
			firstEnabledChannel = i;
			foundEnabled = true;
			break;
		}
	}

	if(!foundEnabled)
	{
		ChannelsDownloadFinished();
		return false;
	}

	//Request and read waveform descriptor
	string descCmd = "C" + to_string(firstEnabledChannel + 1) + ":WF? DESC";
	m_transport->SendCommandQueued(descCmd);
	m_transport->FlushCommandQueue();

	if(!ReadWaveformBlock(firstEnabledChannel, wavedesc))
	{
		LogError("Failed to read waveform descriptor\n");
		ChannelsDownloadFinished();
		return false;
	}

	if(wavedesc.size() < 346)
	{
		LogError("Waveform descriptor too short: %zu bytes\n", wavedesc.size());
		ChannelsDownloadFinished();
		return false;
	}

	//Extract timestamp from descriptor
	auto pdesc = (unsigned char*)wavedesc.data();
	double basetime;
	time_t ttime = ExtractTimestamp(pdesc, basetime);

	//Read waveform data for each enabled channel
	for(size_t i = 0; i < m_analogChannelCount; i++)
	{
		if(!IsChannelEnabled(i))
			continue;

		ChannelsDownloadStatusUpdate(i, InstrumentChannel::DownloadState::DOWNLOAD_IN_PROGRESS, 0.0);

		//Get this channel's WAVEDESC for correct vertical scaling
		string channelDesc;
		if(i == firstEnabledChannel)
		{
			channelDesc = wavedesc;
		}
		else
		{
			string chDescCmd = "C" + to_string(i + 1) + ":WF? DESC";
			m_transport->SendCommandQueued(chDescCmd);
			m_transport->FlushCommandQueue();

			if(!ReadWaveformBlock(i, channelDesc))
			{
				LogWarning("Failed to read descriptor for channel %zu\n", i);
				continue;
			}
		}

		//Request waveform data
		string dataCmd = "C" + to_string(i + 1) + ":WF? DAT1";
		m_transport->SendCommandQueued(dataCmd);
		m_transport->FlushCommandQueue();

		string data;
		if(!ReadWaveformBlock(i, data))
		{
			LogWarning("Failed to read waveform from channel %zu\n", i);
			continue;
		}

		auto wfm = ProcessAnalogWaveform(data.data(), data.size(), channelDesc, i);
		if(wfm)
		{
			wfm->m_startTimestamp = ttime;
			wfm->m_startFemtoseconds = static_cast<int64_t>(basetime * FS_PER_SECOND);
			s[GetOscilloscopeChannel(i)] = wfm;
		}

		ChannelsDownloadStatusUpdate(i, InstrumentChannel::DownloadState::DOWNLOAD_FINISHED, 1.0);
	}

	//Store the waveforms
	m_pendingWaveformsMutex.lock();
	m_pendingWaveforms.push_back(s);
	m_pendingWaveformsMutex.unlock();

	if(m_triggerOneShot)
		m_triggerArmed = false;

	ChannelsDownloadFinished();

	return true;
}

bool LeCroyLT264Oscilloscope::ReadWaveformBlock(size_t /*channel*/, string& data)
{
	//LeCroy waveform response format:
	//Prefix: "DESC,\n" or "DAT1,\n" (text header)
	//Then: "#9000000346" (IEEE 488.2 definite length block header)
	//Then: <binary data>

	//Read the header portion
	char header[32] = {0};
	size_t headerRead = m_transport->ReadRawData(24, (unsigned char*)header);
	if(headerRead == 0)
	{
		LogError("Failed to read waveform header\n");
		return false;
	}

	//Find the '#' in the header
	char* hashPtr = strchr(header, '#');
	if(!hashPtr)
	{
		LogError("Invalid waveform header format\n");
		return false;
	}

	size_t hashPos = hashPtr - header;

	//Get number of digits
	int numDigits = hashPtr[1] - '0';
	if(numDigits < 1 || numDigits > 9)
	{
		LogError("Invalid block header digit count\n");
		return false;
	}

	//Extract length
	char lenStr[16] = {0};
	strncpy(lenStr, hashPtr + 2, numDigits);
	size_t blockLen = atoi(lenStr);

	//Calculate how much data we already have in the header buffer
	size_t dataStartInHeader = hashPos + 2 + numDigits;
	size_t dataInHeader = 0;
	if(headerRead > dataStartInHeader)
		dataInHeader = headerRead - dataStartInHeader;

	//Allocate buffer for full data
	data.resize(blockLen);

	//Copy any data we already have from header
	if(dataInHeader > 0)
	{
		size_t toCopy = min(dataInHeader, blockLen);
		memcpy(&data[0], header + dataStartInHeader, toCopy);
	}

	//Read remaining data
	size_t remaining = blockLen - dataInHeader;
	size_t offset = dataInHeader;

	while(remaining > 0)
	{
		size_t chunkSize = min(remaining, (size_t)65536);
		size_t bytesRead = m_transport->ReadRawData(chunkSize, (unsigned char*)&data[offset]);

		if(bytesRead == 0)
		{
			LogWarning("Read stalled at %zu/%zu bytes\n", offset, blockLen);
			data.resize(offset);
			break;
		}

		offset += bytesRead;
		remaining -= bytesRead;
	}

	//Read trailing newline if present
	char nl;
	m_transport->ReadRawData(1, (unsigned char*)&nl);

	return data.size() > 0;
}

time_t LeCroyLT264Oscilloscope::ExtractTimestamp(unsigned char* wavedesc, double& basetime)
{
	/*
		Timestamp format in WAVEDESC:
		Offset 296-303: double seconds (fractional seconds)
		Offset 304: byte minutes
		Offset 305: byte hours
		Offset 306: byte days
		Offset 307: byte months
		Offset 308-309: uint16 year
	*/

	//Extract fractional seconds
	double fseconds = *reinterpret_cast<const double*>(wavedesc + 296);
	uint8_t seconds = floor(fseconds);
	basetime = fseconds - seconds;

	//Build timestamp string
	char tblock[64] = {0};
	snprintf(tblock, sizeof(tblock), "%d-%d-%d %d:%02d:%02d",
		*reinterpret_cast<uint16_t*>(wavedesc + 308),  //year
		wavedesc[307],  //month
		wavedesc[306],  //day
		wavedesc[305],  //hour
		wavedesc[304],  //minute
		seconds);

	//Parse to time_t
	struct tm tm;
	memset(&tm, 0, sizeof(tm));

	if(strptime(tblock, "%Y-%m-%d %H:%M:%S", &tm) != nullptr)
		return mktime(&tm);

	//Fallback to current time
	return time(nullptr);
}

WaveformBase* LeCroyLT264Oscilloscope::ProcessAnalogWaveform(
	const char* data,
	size_t datalen,
	const string& wavedesc,
	size_t channel)
{
	//Get probe attenuation and voltage range for this channel
	double probeAtten = GetChannelAttenuation(channel);
	float displayRange = GetChannelVoltageRange(channel, 0);

	if(wavedesc.size() < 346)
	{
		LogError("Wavedesc too short (%zu bytes)\n", wavedesc.size());
		return nullptr;
	}

	auto pdesc = (unsigned char*)wavedesc.data();

	//WAVEDESC calibration offsets
	int vgain_offset = 156;
	int voff_offset = 160;
	int interval_offset = 176;
	int hoffset_offset = 180;

	float v_gain, v_off, interval_sec;
	double h_off_sec;

	//Helper to read big-endian float
	auto readBEFloat = [](const unsigned char* p) -> float {
		uint32_t val = (p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3];
		float f;
		memcpy(&f, &val, sizeof(f));
		return f;
	};

	//Helper to read big-endian double
	auto readBEDouble = [](const unsigned char* p) -> double {
		uint64_t val = ((uint64_t)p[0] << 56) | ((uint64_t)p[1] << 48) | ((uint64_t)p[2] << 40) | ((uint64_t)p[3] << 32)
		             | ((uint64_t)p[4] << 24) | ((uint64_t)p[5] << 16) | ((uint64_t)p[6] << 8) | p[7];
		double d;
		memcpy(&d, &val, sizeof(d));
		return d;
	};

	//Try reading as big-endian
	float v_gain_BE = readBEFloat(pdesc + vgain_offset);
	float v_off_BE = readBEFloat(pdesc + voff_offset);
	float interval_BE = readBEFloat(pdesc + interval_offset);

	//Try reading as little-endian (native)
	float v_gain_LE = *reinterpret_cast<const float*>(pdesc + vgain_offset);
	float v_off_LE = *reinterpret_cast<const float*>(pdesc + voff_offset);
	float interval_LE = *reinterpret_cast<const float*>(pdesc + interval_offset);

	//Check both v_gain AND interval for reasonableness
	bool v_gain_BE_ok = (v_gain_BE > 1e-7f && v_gain_BE < 1.0f);
	bool v_gain_LE_ok = (v_gain_LE > 1e-7f && v_gain_LE < 1.0f);
	bool interval_BE_ok = (interval_BE > 1e-12f && interval_BE < 1.0f);
	bool interval_LE_ok = (interval_LE > 1e-12f && interval_LE < 1.0f);

	bool useBE = v_gain_BE_ok && interval_BE_ok;
	bool useLE = v_gain_LE_ok && interval_LE_ok;

	if(useBE && !useLE)
	{
		v_gain = v_gain_BE;
		v_off = v_off_BE;
		interval_sec = interval_BE;
		h_off_sec = readBEDouble(pdesc + hoffset_offset);
	}
	else if(useLE && !useBE)
	{
		v_gain = v_gain_LE;
		v_off = v_off_LE;
		interval_sec = interval_LE;
		h_off_sec = *reinterpret_cast<const double*>(pdesc + hoffset_offset);
	}
	else if(useBE)
	{
		//Both valid, prefer big-endian (more common for LeCroy)
		v_gain = v_gain_BE;
		v_off = v_off_BE;
		interval_sec = interval_BE;
		h_off_sec = readBEDouble(pdesc + hoffset_offset);
	}
	else
	{
		//Fallback defaults
		v_gain = 0.001f;
		v_off = 0.0f;
		interval_sec = 1e-7f;
		h_off_sec = 0.0;
	}

	float interval = interval_sec * FS_PER_SECOND;
	double h_off = h_off_sec * FS_PER_SECOND;

	double h_off_frac = fmod(h_off, interval);
	if(h_off_frac < 0)
		h_off_frac = interval + h_off_frac;

	size_t num_samples = datalen / 2;
	if(num_samples == 0)
	{
		LogError("No samples in waveform data\n");
		return nullptr;
	}

	//Create the waveform
	auto cap = AllocateAnalogWaveform(m_nickname + ".wfm");
	cap->m_timescale = round(interval);
	cap->m_triggerPhase = h_off_frac;
	cap->PrepareForCpuAccess();
	cap->Resize(num_samples);

	const unsigned char* bdata = reinterpret_cast<const unsigned char*>(data);
	float* samples = cap->m_samples.GetCpuPointer();

	int16_t minRaw = 32767, maxRaw = -32768;

	//Detect if data is 8-bit in 16-bit words (high byte always 0x00)
	size_t highByteZero = 0;
	for(size_t i = 0; i < num_samples; i++)
	{
		if(bdata[i*2 + 1] == 0x00)
			highByteZero++;
	}

	bool is8Bit = (100.0f * highByteZero / num_samples > 99.0f);

	if(is8Bit)
	{
		//Use VDIV-based gain for correct display scaling
		v_gain = displayRange / 256.0f;
	}

	for(size_t i = 0; i < num_samples; i++)
	{
		int16_t raw;

		if(is8Bit)
		{
			//LT264 uses signed 8-bit data (two's complement)
			int8_t rawSigned = (int8_t)bdata[i*2];
			raw = rawSigned;
		}
		else
		{
			//16-bit signed little-endian
			raw = (int16_t)(bdata[i*2] | (bdata[i*2 + 1] << 8));
		}

		samples[i] = (raw * v_gain - v_off) * probeAtten;

		if(raw < minRaw) minRaw = raw;
		if(raw > maxRaw) maxRaw = raw;
	}

	cap->MarkSamplesModifiedFromCpu();

	//Warn if signal is clipping
	if(is8Bit && (minRaw <= -126 || maxRaw >= 126))
	{
		LogWarning("Signal may be clipping (ADC range: %d to %d). Consider increasing V/div.\n",
			minRaw, maxRaw);
	}

	return cap;
}

void LeCroyLT264Oscilloscope::Start()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	PushTrigger();

	//Clear any stale status before arming
	m_transport->SendCommandQueuedWithReply("INR?");

	m_transport->SendCommandQueued("TRMD NORM");
	m_transport->SendCommandQueued("ARM");
	m_transport->FlushCommandQueue();

	//Small delay to let scope arm
	std::this_thread::sleep_for(std::chrono::milliseconds(100));

	m_triggerArmed = true;
	m_triggerOneShot = false;
}

void LeCroyLT264Oscilloscope::StartSingleTrigger()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//Clear any stale status before arming
	m_transport->SendCommandQueuedWithReply("INR?");

	m_transport->SendCommandQueued("TRMD SINGLE");
	m_transport->SendCommandQueued("ARM");
	m_transport->FlushCommandQueue();
	m_triggerArmed = true;
	m_triggerOneShot = true;
}

void LeCroyLT264Oscilloscope::Stop()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	m_transport->SendCommandQueued("STOP");
	m_transport->FlushCommandQueue();
	m_triggerArmed = false;
	m_triggerOneShot = false;
}

void LeCroyLT264Oscilloscope::ForceTrigger()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	m_transport->SendCommandQueued("TRMD SINGLE");
	m_transport->SendCommandQueued("ARM");
	m_transport->FlushCommandQueue();
	m_triggerArmed = true;
	m_triggerOneShot = true;
}

bool LeCroyLT264Oscilloscope::IsTriggerArmed()
{
	return m_triggerArmed;
}

void LeCroyLT264Oscilloscope::PushTrigger()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	auto trig = GetTrigger();
	if(!trig)
		return;

	auto edge = dynamic_cast<EdgeTrigger*>(trig);
	if(edge)
	{
		//Get trigger source channel
		auto chan = edge->GetInput(0).m_channel;
		if(!chan)
			return;

		string chanName = chan->GetHwname();

		//Set trigger source
		//For LT264: use simple format "TRSE EDGE,SR,<channel>,HT,OFF"
		//HT,OFF means hold-off is disabled
		m_transport->SendCommandQueued("TRSE EDGE,SR," + chanName + ",HT,OFF");

		//Set trigger level - TRLV is short for TRIG_LEVEL
		char cmd[128];
		snprintf(cmd, sizeof(cmd), "%s:TRLV %.4f V", chanName.c_str(), edge->GetLevel());
		m_transport->SendCommandQueued(cmd);

		//Set trigger slope - TRSL is short for TRIG_SLOPE
		//Values: POS, NEG, WINDOW
		string slope;
		switch(edge->GetType())
		{
			case EdgeTrigger::EDGE_RISING:
				slope = "POS";
				break;
			case EdgeTrigger::EDGE_FALLING:
				slope = "NEG";
				break;
			case EdgeTrigger::EDGE_ANY:
				slope = "EITHER";
				break;
			default:
				slope = "POS";
				break;
		}
		m_transport->SendCommandQueued(chanName + ":TRSL " + slope);

		//Set trigger coupling
		m_transport->SendCommandQueued(chanName + ":TRCP DC");
		m_transport->FlushCommandQueue();
	}
}

void LeCroyLT264Oscilloscope::PullTrigger()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//Create edge trigger (most common on this scope)
	auto trig = new EdgeTrigger(this);

	//Default to first channel as trigger source
	if(m_channels.size() > 0)
		trig->SetInput(0, StreamDescriptor(GetOscilloscopeChannel(0), 0), true);

	//Query trigger level - TRLV is short for TRIG_LEVEL
	if(m_channels.size() > 0)
	{
		string levelCmd = m_channels[0]->GetHwname() + ":TRLV?";
		string reply = m_transport->SendCommandQueuedWithReply(levelCmd);
		trig->SetLevel(atof(reply.c_str()));
	}

	//Query trigger slope - TRSL is short for TRIG_SLOPE
	if(m_channels.size() > 0)
	{
		string slopeCmd = m_channels[0]->GetHwname() + ":TRSL?";
		string reply = m_transport->SendCommandQueuedWithReply(slopeCmd);

		if(reply.find("POS") != string::npos)
			trig->SetType(EdgeTrigger::EDGE_RISING);
		else if(reply.find("NEG") != string::npos)
			trig->SetType(EdgeTrigger::EDGE_FALLING);
		else if(reply.find("EITHER") != string::npos)
			trig->SetType(EdgeTrigger::EDGE_ANY);
		else
			trig->SetType(EdgeTrigger::EDGE_RISING);
	}

	SetTrigger(trig);
}

vector<string> LeCroyLT264Oscilloscope::GetTriggerTypes()
{
	vector<string> ret;
	ret.push_back(EdgeTrigger::GetTriggerName());
	return ret;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Timebase configuration

vector<uint64_t> LeCroyLT264Oscilloscope::GetSampleRatesNonInterleaved()
{
	vector<uint64_t> ret;

	//LT264 sample rates (non-interleaved: up to 1 GS/s)
	uint64_t k = 1000;
	uint64_t m = k * k;
	uint64_t g = k * m;

	ret.push_back(500 * k);
	ret.push_back(1 * m);
	ret.push_back(2 * m);
	ret.push_back(5 * m);
	ret.push_back(10 * m);
	ret.push_back(25 * m);
	ret.push_back(50 * m);
	ret.push_back(100 * m);
	ret.push_back(250 * m);
	ret.push_back(500 * m);
	ret.push_back(1 * g);

	return ret;
}

vector<uint64_t> LeCroyLT264Oscilloscope::GetSampleRatesInterleaved()
{
	vector<uint64_t> ret;

	//LT264 interleaved: up to 2 GS/s
	uint64_t k = 1000;
	uint64_t m = k * k;
	uint64_t g = k * m;

	ret.push_back(1 * g);
	ret.push_back(2 * g);

	return ret;
}

set<Oscilloscope::InterleaveConflict> LeCroyLT264Oscilloscope::GetInterleaveConflicts()
{
	set<InterleaveConflict> ret;

	//In interleaved mode, channels are paired
	ret.emplace(InterleaveConflict(GetOscilloscopeChannel(0), GetOscilloscopeChannel(1)));
	ret.emplace(InterleaveConflict(GetOscilloscopeChannel(2), GetOscilloscopeChannel(3)));

	return ret;
}

vector<uint64_t> LeCroyLT264Oscilloscope::GetSampleDepthsNonInterleaved()
{
	vector<uint64_t> ret;

	//LT264 memory depths (100 kpts/channel on this unit)
	uint64_t k = 1000;

	ret.push_back(500);
	ret.push_back(1 * k);
	ret.push_back(2 * k);
	ret.push_back(5 * k);
	ret.push_back(10 * k);
	ret.push_back(25 * k);
	ret.push_back(50 * k);
	ret.push_back(100 * k);

	return ret;
}

vector<uint64_t> LeCroyLT264Oscilloscope::GetSampleDepthsInterleaved()
{
	vector<uint64_t> ret;

	//Interleaved mode combines memory from multiple channels
	//With 100k per channel, interleaved can go up to 200k
	uint64_t k = 1000;

	ret.push_back(50 * k);
	ret.push_back(100 * k);
	ret.push_back(200 * k);

	return ret;
}

uint64_t LeCroyLT264Oscilloscope::GetSampleRate()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	if(m_sampleRate > 0)
		return m_sampleRate;

	//Query timebase and calculate sample rate from it
	string reply = m_transport->SendCommandQueuedWithReply("TDIV?");
	float tdiv = atof(reply.c_str());

	if(tdiv <= 0)
		return 1000000;  //Default 1 MS/s

	//Sample rate = memory_depth / (tdiv * 10 divisions)
	uint64_t depth = GetSampleDepthUnlocked();
	if(depth == 0)
		depth = 10000;

	m_sampleRate = static_cast<uint64_t>(depth / (tdiv * 10.0));
	return m_sampleRate;
}

uint64_t LeCroyLT264Oscilloscope::GetSampleDepth()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);
	return GetSampleDepthUnlocked();
}

uint64_t LeCroyLT264Oscilloscope::GetSampleDepthUnlocked()
{
	if(m_memoryDepth > 0)
		return m_memoryDepth;

	//Query memory size
	string reply = m_transport->SendCommandQueuedWithReply("MSIZ?");

	//Parse memory size - LeCroy returns values like "10K", "100K", etc.
	double value = atof(reply.c_str());

	//Check for suffix multipliers
	if(reply.find('K') != string::npos || reply.find('k') != string::npos)
		value *= 1000;
	else if(reply.find('M') != string::npos || reply.find('m') != string::npos)
		value *= 1000000;

	m_memoryDepth = static_cast<uint64_t>(value);
	return m_memoryDepth;
}

void LeCroyLT264Oscilloscope::SetSampleDepth(uint64_t depth)
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//LT264 requires stopping acquisition before changing memory depth
	bool wasArmed = m_triggerArmed;
	bool wasOneShot = m_triggerOneShot;

	m_transport->SendCommandQueued("STOP");
	m_transport->FlushCommandQueue();
	m_triggerArmed = false;

	//Small delay to let scope settle
	std::this_thread::sleep_for(std::chrono::milliseconds(50));

	char cmd[64];
	snprintf(cmd, sizeof(cmd), "MSIZ %lu", (unsigned long)depth);
	m_transport->SendCommandQueued(cmd);
	m_transport->FlushCommandQueue();

	m_memoryDepth = depth;

	//Restart acquisition if it was running
	if(wasArmed)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		if(wasOneShot)
		{
			m_transport->SendCommandQueued("ARM");
			m_triggerOneShot = true;
		}
		else
		{
			m_transport->SendCommandQueued("TRMD NORM");
		}
		m_transport->FlushCommandQueue();
		m_triggerArmed = true;
	}
}

void LeCroyLT264Oscilloscope::SetSampleRate(uint64_t rate)
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//LeCroy scopes set sample rate indirectly via TDIV
	//TDIV = memory_depth / (sample_rate * 10 divisions)
	uint64_t depth = GetSampleDepthUnlocked();
	if(depth == 0)
		depth = 10000;

	float tdiv = static_cast<float>(depth) / (rate * 10.0f);

	char cmd[64];
	snprintf(cmd, sizeof(cmd), "TDIV %.9fS", tdiv);
	m_transport->SendCommandQueued(cmd);
	m_transport->FlushCommandQueue();

	m_sampleRate = rate;
}

void LeCroyLT264Oscilloscope::SetTriggerOffset(int64_t offset)
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	//Convert from femtoseconds to seconds
	double offset_sec = offset * 1e-15;

	//LT264 expects TRDL without unit suffix, just the number in seconds
	char cmd[64];
	snprintf(cmd, sizeof(cmd), "TRDL %.9f", offset_sec);
	m_transport->SendCommandQueued(cmd);
	m_transport->FlushCommandQueue();

	m_triggerOffset = offset;
}

int64_t LeCroyLT264Oscilloscope::GetTriggerOffset()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	string reply = m_transport->SendCommandQueuedWithReply("TRDL?");
	double offset_sec = atof(reply.c_str());

	//Convert to femtoseconds
	m_triggerOffset = static_cast<int64_t>(offset_sec * FS_PER_SECOND);

	return m_triggerOffset;
}

bool LeCroyLT264Oscilloscope::IsInterleaving()
{
	return m_interleaving;
}

bool LeCroyLT264Oscilloscope::SetInterleaving(bool combine)
{
	m_interleaving = combine;
	return true;
}
