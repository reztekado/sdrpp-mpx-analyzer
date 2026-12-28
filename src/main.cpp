#include <imgui.h>
#include <module.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/widgets/folder_select.h>
#include <signal_path/signal_path.h>
#include <utils/optionlist.h>
#include <utils/flog.h>
#include <filesystem>
#include <regex>
#include <ctime>
#include <cstdarg>
#include <cmath>
#include <dsp/multirate/rational_resampler.h>
#include <radio_interface.h>
#include "mpx_dsp.h"
#include "mpx_phosphor.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

#define MPX_MIN_BANDWIDTH       50000.0
#define MPX_MAX_BANDWIDTH       350000.0
#define MPX_DEFAULT_BANDWIDTH   250000.0

#define MPX_METER_FONT_SCALE    1.4f
#define MPX_CNR_MIN_BANDWIDTH   340000.0f   // Hz: narrower IF filters limit the CNR reading
#define MPX_CNR_GOOD            40.0f       // dB: below this, noise visibly raises the peak readings
#define MPX_MULTIPATH_SYNC_AM   0.02f       // Synchronous AM (RMS) above which echoes visibly disturb the peaks
#define MPX_MULTIPATH_MIN_BANDWIDTH 240000.0
#define MPX_SCOPE_TIMES         6
#define MPX_CHANNEL_RASTER      100000.0    // FM broadcast channel spacing for the carrier offset

#define MPX_LIMIT_MIN           -6.0f   // Range of the MPX power limit setting (dBr)
#define MPX_LIMIT_MAX           12.0f

// Below this channel bandwidth the higher MPX sidebands are cut and the readings are affected
#define MPX_WARN_BANDWIDTH      200000.0

// ITU-R BS.450: pilot 19 kHz +/-2 Hz. Red when far enough off that stereo decoders may not lock
#define MPX_PILOT_WARN_HZ       2.0f
#define MPX_PILOT_BAD_HZ        20.0f

// Peak response time options, in the order of MPX_DEV_RESPONSE_TIMES ("\xC2\xB5" = micro sign)
const char* MPX_RESPONSE_NAMES = "Instant\0" "125 \xC2\xB5s\0" "250 \xC2\xB5s\0" "500 \xC2\xB5s\0" "1 ms\0";
const char* MPX_RESPONSE_KEYS[MPX_DEV_RESPONSE_COUNT] = { "instant", "125us", "250us", "500us", "1ms" };

SDRPP_MOD_INFO{
    /* Name:            */ "mpx_analyzer",
    /* Description:     */ "FM MPX spectrum analyzer and recorder for SDR++",
    /* Author:          */ "Adam Wisher",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

struct MPXMarker {
    double freq;
    const char* label;
};

const MPXMarker MPX_MARKERS[] = {
    { 19000.0, "Pilot" },
    { 38000.0, "38k" },
    { 57000.0, "RDS" },
    { 67000.0, "SCA" },
    { 76000.0, "SCA" },
    { 92000.0, "SCA" }
};

class MPXAnalyzerModule : public ModuleManager::Instance {
public:
    MPXAnalyzerModule(std::string name) : folderSelect("%ROOT%/recordings") {
        this->name = name;
        root = (std::string)core::args["root"];

        // First entry is the default
        sampleTypes.define("int16", "Int16", wav::SAMP_TYPE_INT16);
        sampleTypes.define("int32", "Int32", wav::SAMP_TYPE_INT32);
        sampleTypes.define("float32", "Float32", wav::SAMP_TYPE_FLOAT32);

        loadConfig();

        // Create the VFO and DSP chain
        vfo = createVFO();
        chain.init(vfo->output);
        chain.setAveraging(avgMs);
        chain.setFftSize(fftSizeIndex);
        chain.setAnalysis(showWindow || showScope);
        chain.setDeviationBandLimited(devBandLimited);
        chain.setDeviationResponse(devResponseId);
        chain.start();

        // Optional MPX output to an SDR++ sink (sound device, network...)
        audioSrHandler.ctx = this;
        audioSrHandler.handler = audioSampleRateChanged;
        audioResamp.init(&audioIn, MPX_SAMPLERATE, MPX_SAMPLERATE);
        audioStream.init(&audioResamp.out, &audioSrHandler, MPX_SAMPLERATE);
        if (audioOutput) { startAudioOutput(); }

        // Draw the window every frame (not only when the menu is open) and block waterfall input under it
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        inputHandler.ctx = this;
        inputHandler.handler = inputProcess;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::waterfall.onInputProcess.bindHandler(&inputHandler);

        gui::menu.registerEntry(name, menuHandler, this, this);
    }

    ~MPXAnalyzerModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        gui::waterfall.onInputProcess.unbindHandler(&inputHandler);
        chain.stopRecording();
        stopAudioOutput();
        chain.stop();
        if (vfo) { sigpath::vfoManager.deleteVFO(vfo); }
    }

    void postInit() {}

    void enable() {
        vfo = createVFO();
        chain.setInput(vfo->output);
        chain.resetMeasurements();
        chain.start();
        enabled = true;
        if (audioOutput) { startAudioOutput(); }
    }

    void disable() {
        chain.stopRecording();
        stopAudioOutput();
        chain.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
        enabled = false;
    }

    bool isEnabled() {
        return enabled;
    }

private:
    void loadConfig() {
        config.acquire();
        bool created = false;
        if (!config.conf.contains(name)) {
            config.conf[name] = json::object();
            created = true;
        }
        json& conf = config.conf[name];
        if (conf.contains("followVfo")) { followName = conf["followVfo"]; }
        if (conf.contains("bandwidth")) { bandwidth = conf["bandwidth"]; }
        if (conf.contains("showWindow")) { showWindow = conf["showWindow"]; }
        if (conf.contains("showScope")) { showScope = conf["showScope"]; }
        if (conf.contains("scopeSignal")) { scopeSignal = std::clamp<int>(conf["scopeSignal"], 0, 4); }
        if (conf.contains("scopePersist")) { scopePersist = std::clamp<int>(conf["scopePersist"], 0, 4); }
        if (conf.contains("scopeTime")) { scopeTime = std::clamp<int>(conf["scopeTime"], 0, MPX_SCOPE_TIMES - 1); }
        if (conf.contains("avgMs")) { avgMs = conf["avgMs"]; }
        if (conf.contains("fftSize")) { fftSizeIndex = std::clamp<int>(conf["fftSize"], 0, MPX_FFT_SIZE_COUNT - 1); }
        if (conf.contains("maxFreq")) { maxFreq = conf["maxFreq"]; }
        if (conf.contains("dbMin")) { dbMin = conf["dbMin"]; }
        if (conf.contains("dbMax")) { dbMax = conf["dbMax"]; }
        if (conf.contains("peakHold")) { peakHold = conf["peakHold"]; }
        if (conf.contains("levelUnits")) { levelPercent = (conf["levelUnits"] == "percent"); }
        if (conf.contains("mpxLimit") && conf["mpxLimit"].is_number()) {
            mpxLimitDBr = std::clamp<float>(conf["mpxLimit"], MPX_LIMIT_MIN, MPX_LIMIT_MAX);
        }
        if (conf.contains("devBandwidth")) { devBandLimited = (conf["devBandwidth"] == "60k"); }
        if (conf.contains("devResponse")) {
            for (int i = 0; i < MPX_DEV_RESPONSE_COUNT; i++) {
                if (conf["devResponse"] == MPX_RESPONSE_KEYS[i]) { devResponseId = i; }
            }
        }
        if (conf.contains("recPath")) { folderSelect.setPath(conf["recPath"]); }
        if (conf.contains("sampleType") && sampleTypes.keyExists(conf["sampleType"])) {
            sampleTypeId = sampleTypes.keyId(conf["sampleType"]);
        }
#ifndef __ANDROID__
        if (conf.contains("audioOutput")) { audioOutput = conf["audioOutput"]; }
#endif
        config.release(created);

        bandwidth = std::clamp<double>(bandwidth, MPX_MIN_BANDWIDTH, MPX_MAX_BANDWIDTH);
        maxFreq = std::clamp<float>(maxFreq, 20.0f, MPX_SAMPLERATE / 2000.0f);
    }

    // The MPX is registered as an SDR++ audio stream named after this instance. The output device and
    // sample rate are chosen in the Sinks menu; 192kHz passes the MPX through unchanged.
    void startAudioOutput() {
        if (audioRunning) { return; }
        audioResamp.start();
        sigpath::sinkManager.registerStream(name, &audioStream);
        audioStream.start();
        chain.setAudioOutput(&audioIn);
        audioRunning = true;
    }

    void stopAudioOutput() {
        if (!audioRunning) { return; }
        chain.setAudioOutput(NULL);
        sigpath::sinkManager.unregisterStream(name);
        audioResamp.stop();
        audioRunning = false;
    }

    // Called when the sink selects a sample rate for our stream
    static void audioSampleRateChanged(float sampleRate, void* ctx) {
        MPXAnalyzerModule* _this = (MPXAnalyzerModule*)ctx;
        _this->audioResamp.setOutSamplerate(sampleRate);
    }

    template <class T>
    void saveSetting(const char* key, T value) {
        config.acquire();
        config.conf[name][key] = value;
        config.release(true);
    }

    // Returns the followed VFO, or NULL when not following or it doesn't exist
    ImGui::WaterfallVFO* getFollowedVFO() {
        if (followName.empty() || followName == name) { return NULL; }
        auto it = gui::waterfall.vfos.find(followName);
        return (it != gui::waterfall.vfos.end()) ? it->second : NULL;
    }

    // Conditions that make the MPX readings unreliable, shown in the menu and on the spectrum
    std::vector<std::string> getWarnings() {
        std::vector<std::string> warnings;
        if (!enabled) { return warnings; }
        if (sigpath::iqFrontEnd.getSampleRate() < MPX_IF_SAMPLERATE) {
            warnings.push_back("Source sample rate is below 384 kS/s");
        }
        if (getFollowedVFO() && core::modComManager.interfaceExists(followName) &&
            core::modComManager.getModuleName(followName) == "radio") {
            int mode = -1;
            core::modComManager.callInterface(followName, RADIO_IFACE_CMD_GET_MODE, NULL, &mode);
            if (mode >= 0 && mode != RADIO_IFACE_MODE_WFM) { warnings.push_back(followName + " is not in WFM mode"); }
        }
        if (vfo && vfo->getBandwidth() < MPX_WARN_BANDWIDTH) {
            warnings.push_back("Bandwidth below 200 kHz affects the readings");
        }
        // Narrower filters add synchronous AM of their own. NAN (no value yet) compares false
        if (vfo && vfo->getBandwidth() >= MPX_MULTIPATH_MIN_BANDWIDTH && chain.getSyncAm() > MPX_MULTIPATH_SYNC_AM) {
            warnings.push_back("Multipath: peak readings unreliable");
        }
        return warnings;
    }

    VFOManager::VFO* createVFO() {
        double offset = 0.0;
        double bw = bandwidth;
        ImGui::WaterfallVFO* followed = getFollowedVFO();
        if (followed) {
            offset = followed->centerOffset;
            bw = std::clamp<double>(followed->bandwidth, MPX_MIN_BANDWIDTH, MPX_MAX_BANDWIDTH);
        }
        VFOManager::VFO* v = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, offset, bw, MPX_IF_SAMPLERATE, MPX_MIN_BANDWIDTH, MPX_MAX_BANDWIDTH, true);
        v->setColor(IM_COL32(255, 160, 0, 40));
        return v;
    }

    // Keep our VFO on top of the followed one, with the same filter bandwidth
    void followVFO() {
        if (!enabled || !vfo) { return; }
        ImGui::WaterfallVFO* followed = getFollowedVFO();
        if (!followed) { return; }

        double offset = followed->centerOffset;
        if (vfo->wtfVFO->centerOffset != offset) { vfo->setCenterOffset(offset); }

        double bw = std::clamp<double>(followed->bandwidth, MPX_MIN_BANDWIDTH, MPX_MAX_BANDWIDTH);
        if (vfo->getBandwidth() != bw) { vfo->setBandwidth(bw); }

        // Our VFO can't be moved while following, so hand the selection back to the followed VFO
        if (gui::waterfall.selectedVFO == name) {
            gui::waterfall.selectedVFO = followName;
            gui::waterfall.selectedVFOChanged = true;
        }
    }

    // Re-measure SDR++'s VFO response and rebuild the equalizer when the IQ sample rate changes
    void updateEqualizer() {
        if (!enabled) { return; }
        double rate = sigpath::iqFrontEnd.getSampleRate();
        if (!std::isfinite(rate) || rate <= 0.0 || rate == eqRate) { return; }

        // Below 384kHz the VFO upsamples and the probe tones would alias: no correction (pass-through).
        // This is also the rate sources report with no device connected (e.g. RTL-SDR: 250 kS/s)
        if (rate < MPX_IF_SAMPLERATE) {
            dsp::tap<float> passThrough = dsp::taps::alloc<float>(1);
            passThrough.taps[0] = 1.0f;
            chain.setEqualizer(passThrough);
            eqRate = rate;
            eqRippleDb = 0.0f;
            eqActive = false;
            return;
        }

        int frontDecim = 1;
        core::configManager.acquire();
        if (core::configManager.conf.contains("decimation") && core::configManager.conf["decimation"].is_number()) {
            frontDecim = std::max<int>(1, core::configManager.conf["decimation"]);
        }
        core::configManager.release();

        std::vector<double> resp = MPXChain::measureVfoResponse(rate, frontDecim);
        chain.setEqualizer(MPXChain::designEqualizer(resp));
        eqRate = rate;
        eqActive = true;

        eqRippleDb = 0.0f;
        for (size_t k = 0; k < resp.size() && k * MPX_EQ_PROBE_STEP <= MPX_EQ_MAX_FREQ; k++) {
            eqRippleDb = std::max<float>(eqRippleDb, fabsf(20.0f * log10f(resp[k])));
        }
        flog::info("MPX Analyzer: corrected up to {0:.2f} dB of SDR++ VFO ripple at {1:.0f} S/s (decimation {2})", eqRippleDb, rate, frontDecim);
    }

    // Measurements from a different station or filter setting shouldn't be mixed
    void checkRetune() {
        if (!enabled || !vfo) { return; }
        double freq = getFrequency();
        double bw = vfo->getBandwidth();
        if (freq != measFreq || bw != measBandwidth) {
            chain.resetMeasurements();
            measFreq = freq;
            measBandwidth = bw;
        }
    }

    void updateFollowList() {
        followList.clear();
        followList.define("", "None", "");
        for (auto const& [vfoName, wtfVfo] : gui::waterfall.vfos) {
            if (vfoName == name) { continue; }
            followList.define(vfoName, vfoName, vfoName);
        }
        // Keep a configured VFO selectable even if it doesn't exist (yet)
        if (!followList.keyExists(followName)) {
            followList.define(followName, followName + " (not found)", followName);
        }
        followId = followList.keyId(followName);
    }

    double getFrequency() {
        double freq = gui::waterfall.getCenterFrequency();
        if (vfo) { freq += vfo->wtfVFO->generalOffset; }
        return freq;
    }

    std::string expandString(std::string input) {
        input = std::regex_replace(input, std::regex("%ROOT%"), root);
        return std::regex_replace(input, std::regex("//"), "/");
    }

    std::string genFileName() {
        time_t now = time(0);
        tm* ltm = localtime(&now);
        char buf[256];
        snprintf(buf, sizeof(buf), "mpx_%.0lfHz_%04d%02d%02d_%02d%02d%02d", getFrequency(),
                 ltm->tm_year + 1900, ltm->tm_mon + 1, ltm->tm_mday, ltm->tm_hour, ltm->tm_min, ltm->tm_sec);
        std::string base = expandString(folderSelect.path + "/" + buf);

        // Don't overwrite an existing file (e.g. two splits within the same second)
        std::string path = base + ".wav";
        for (int i = 1; std::filesystem::exists(path); i++) {
            path = base + "_" + std::to_string(i) + ".wav";
        }
        return path;
    }

    void startRecording() {
        if (!folderSelect.pathIsValid()) { return; }
        chain.startRecording([this]() { return genFileName(); }, sampleTypes.value(sampleTypeId));
    }

    static void menuHandler(void* ctx) {
        MPXAnalyzerModule* _this = (MPXAnalyzerModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        // Tuning
        _this->updateFollowList();
        ImGui::LeftLabel("Follow VFO");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##_mpx_follow_", _this->name), &_this->followId, _this->followList.txt)) {
            _this->followName = _this->followList.key(_this->followId);
            _this->saveSetting("followVfo", _this->followName);

            // Back to our own bandwidth when no longer following
            if (_this->vfo && !_this->getFollowedVFO()) { _this->vfo->setBandwidth(_this->bandwidth); }
        }

        // While following, the bandwidth comes from the followed VFO and is only displayed here
        bool following = (_this->getFollowedVFO() != NULL);
        float bwKHz = ((following && _this->vfo) ? _this->vfo->getBandwidth() : _this->bandwidth) / 1000.0;
        ImGui::LeftLabel("IF Bandwidth");
        ImGui::FillWidth();
        if (following) { style::beginDisabled(); }
        if (ImGui::SliderFloat(CONCAT("##_mpx_bw_", _this->name), &bwKHz, MPX_MIN_BANDWIDTH / 1000.0, MPX_MAX_BANDWIDTH / 1000.0, following ? "%.0f kHz (followed)" : "%.0f kHz")) {
            _this->bandwidth = std::round(bwKHz) * 1000.0;
            if (_this->vfo) { _this->vfo->setBandwidth(_this->bandwidth); }
            _this->saveSetting("bandwidth", _this->bandwidth);
        }
        if (following) { style::endDisabled(); }

        for (auto const& w : _this->getWarnings()) {
            ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "%s", w.c_str());
        }
        if (_this->enabled && _this->eqActive) {
            ImGui::TextDisabled("VFO ripple corrected: %.2f dB", _this->eqRippleDb);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("SDR++'s channel resampler has a small passband ripple at this sample rate.\n"
                                  "It is measured and corrected so levels read accurately.");
            }
        }

        // Display
        if (ImGui::Checkbox(CONCAT("Show MPX scope##_mpx_scope_", _this->name), &_this->showScope)) {
            _this->saveSetting("showScope", _this->showScope);
        }
        if (ImGui::Checkbox(CONCAT("Show MPX window##_mpx_show_", _this->name), &_this->showWindow)) {
            _this->saveSetting("showWindow", _this->showWindow);
        }

        ImGui::LeftLabel("FFT size");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##_mpx_fft_", _this->name), &_this->fftSizeIndex, "4096\0" "8192\0" "16384\0")) {
            _this->chain.setFftSize(_this->fftSizeIndex);
            _this->saveSetting("fftSize", _this->fftSizeIndex);
        }

        ImGui::LeftLabel("Averaging");
        ImGui::FillWidth();
        if (ImGui::SliderInt(CONCAT("##_mpx_avg_", _this->name), &_this->avgMs, 0, 2000, "%d ms")) {
            _this->chain.setAveraging(_this->avgMs);
            _this->saveSetting("avgMs", _this->avgMs);
        }

        ImGui::LeftLabel("Max Freq");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##_mpx_maxfreq_", _this->name), &_this->maxFreq, 20.0f, MPX_SAMPLERATE / 2000.0f, "%.0f kHz")) {
            _this->saveSetting("maxFreq", _this->maxFreq);
        }

        ImGui::LeftLabel("dB Max");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##_mpx_dbmax_", _this->name), &_this->dbMax, -60.0f, 20.0f, "%.0f dB")) {
            _this->dbMax = std::max<float>(_this->dbMax, _this->dbMin + 10.0f);
            _this->saveSetting("dbMax", _this->dbMax);
        }

        ImGui::LeftLabel("dB Min");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##_mpx_dbmin_", _this->name), &_this->dbMin, -160.0f, -20.0f, "%.0f dB")) {
            _this->dbMin = std::min<float>(_this->dbMin, _this->dbMax - 10.0f);
            _this->saveSetting("dbMin", _this->dbMin);
        }

        if (ImGui::Checkbox(CONCAT("Peak hold##_mpx_peak_", _this->name), &_this->peakHold)) {
            _this->chain.resetPeak();
            _this->saveSetting("peakHold", _this->peakHold);
        }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Reset peak##_mpx_peak_reset_", _this->name))) {
            _this->chain.resetPeak();
        }

        // Units for deviation, pilot and RDS levels
        int unitId = _this->levelPercent ? 1 : 0;
        ImGui::LeftLabel("Level units");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##_mpx_units_", _this->name), &unitId, "kHz\0% (100% = 75 kHz)\0")) {
            _this->levelPercent = (unitId == 1);
            _this->saveSetting("levelUnits", std::string(_this->levelPercent ? "percent" : "khz"));
        }

        // MPX power above this limit is shown in amber
        ImGui::LeftLabel("MPX limit");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##_mpx_limit_", _this->name), &_this->mpxLimitDBr, MPX_LIMIT_MIN, MPX_LIMIT_MAX, "%+.1f dBr")) {
            _this->mpxLimitDBr = std::round(_this->mpxLimitDBr * 2.0f) / 2.0f;
            _this->saveSetting("mpxLimit", _this->mpxLimitDBr);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("MPX power is shown in amber above this level.\n0 dBr in most countries; some allow +3 or +6 dBr.");
        }

        // Bandwidth of the deviation measurement only (MPX power, pilot and RDS always use the full band)
        int devBwId = _this->devBandLimited ? 1 : 0;
        ImGui::LeftLabel("Deviation BW");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##_mpx_devbw_", _this->name), &devBwId, "Full\0" "60 kHz\0")) {
            _this->devBandLimited = (devBwId == 1);
            _this->chain.setDeviationBandLimited(_this->devBandLimited);
            _this->saveSetting("devBandwidth", std::string(_this->devBandLimited ? "60k" : "full"));
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Full: deviation includes everything up to 96 kHz (subcarriers and receiver noise).\n"
                              "60 kHz: leaves out most receiver noise; subcarriers above 60 kHz (e.g. SCA, DARC) don't count.");
        }

        // Peak response time of the deviation measurement
        ImGui::LeftLabel("Peak response");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##_mpx_devresp_", _this->name), &_this->devResponseId, MPX_RESPONSE_NAMES)) {
            _this->chain.setDeviationResponse(_this->devResponseId);
            _this->saveSetting("devResponse", std::string(MPX_RESPONSE_KEYS[_this->devResponseId]));
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("How long an excursion must last to count at its full level.\n"
                              "Instant: the highest sample. Longer times read short spikes and noise lower,\n"
                              "while tones and sustained modulation still read their full peak.");
        }

#ifndef __ANDROID__
        // Audio output
        if (ImGui::Checkbox(CONCAT("Audio output##_mpx_audio_", _this->name), &_this->audioOutput)) {
            if (_this->audioOutput && _this->enabled) {
                _this->startAudioOutput();
            }
            else {
                _this->stopAudioOutput();
            }
            _this->saveSetting("audioOutput", _this->audioOutput);
        }
        if (_this->audioRunning) {
            ImGui::TextWrapped("Choose the device for stream \"%s\" in the Sinks menu, at 192000 Hz.", _this->name.c_str());
            float outRate = _this->audioStream.getSampleRate();
            if (outRate < MPX_SAMPLERATE) {
                ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "Output is %.0f Hz: MPX above %.0f kHz is lost", outRate, outRate / 2000.0f);
            }
        }
#endif

        // Recording
        bool recording = _this->chain.isRecording();
        if (recording) { style::beginDisabled(); }
        if (_this->folderSelect.render("##_mpx_rec_fold_" + _this->name)) {
            if (_this->folderSelect.pathIsValid()) {
                _this->saveSetting("recPath", _this->folderSelect.path);
            }
        }

        ImGui::LeftLabel("Sample type");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##_mpx_st_", _this->name), &_this->sampleTypeId, _this->sampleTypes.txt)) {
            _this->saveSetting("sampleType", _this->sampleTypes.key(_this->sampleTypeId));
        }
        if (recording) { style::endDisabled(); }

        if (!recording) {
            bool canRecord = _this->folderSelect.pathIsValid();
            if (!canRecord) { style::beginDisabled(); }
            if (ImGui::Button(CONCAT("Record MPX##_mpx_rec_", _this->name), ImVec2(menuWidth, 0))) {
                _this->startRecording();
            }
            if (!canRecord) { style::endDisabled(); }
            ImGui::TextUnformatted("Idle --:--:--");
        }
        else {
            if (ImGui::Button(CONCAT("Stop##_mpx_rec_", _this->name), ImVec2(menuWidth, 0))) {
                _this->chain.stopRecording();
            }
            uint64_t seconds = _this->chain.getRecordedSamples() / (uint64_t)MPX_SAMPLERATE;
            ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), "Recording %02d:%02d:%02d", (int)(seconds / 3600), (int)((seconds / 60) % 60), (int)(seconds % 60));
            std::string file = std::filesystem::path(_this->chain.getRecordingPath()).filename().string();
            ImGui::TextWrapped("%s", file.c_str());
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        MPXAnalyzerModule* _this = (MPXAnalyzerModule*)ctx;
        _this->followVFO();
        _this->updateEqualizer();
        _this->checkRetune();

        // Only compute the spectrum and measurements while the popup is open
        _this->chain.setAnalysis(_this->showWindow || _this->showScope);
        _this->drawWindow();
        _this->drawScope();
    }

    static void inputProcess(ImGui::WaterFall::InputHandlerArgs args, void* ctx) {
        MPXAnalyzerModule* _this = (MPXAnalyzerModule*)ctx;
        ImVec2 mouse = ImGui::GetMousePos();
        bool inside = _this->winVisible && mouse.x >= _this->winMin.x && mouse.y >= _this->winMin.y && mouse.x < _this->winMax.x && mouse.y < _this->winMax.y;

        // A click that starts on the window keeps the waterfall locked until released (e.g. while dragging the window)
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) || ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
            _this->mouseCaptured = inside;
        }
        else if (!ImGui::IsMouseDown(ImGuiMouseButton_Left) && !ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
            _this->mouseCaptured = false;
        }

        inside = inside || (_this->showScope && mouse.x >= _this->scopeMin.x && mouse.y >= _this->scopeMin.y && mouse.x < _this->scopeMax.x && mouse.y < _this->scopeMax.y);
        if (inside || _this->mouseCaptured) { gui::waterfall.inputHandled = true; }
    }

    void scopeReadout(const char* label, bool valid, float khz, float limit) {
        char buf[64] = "--";
        if (valid) { formatLevel(buf, sizeof(buf), khz, levelPercent, false); }
        ImVec4 col = ImGui::GetStyleColorVec4(ImGuiCol_Text);
        if (valid && khz > limit) { col = ImVec4(1.0f, 0.7f, 0.0f, 1.0f); }
        if (valid && khz > MPX_DEVIATION / 1000.0) { col = ImVec4(1.0f, 0.2f, 0.2f, 1.0f); }
        ImGui::TextColored(col, "%s %s", label, buf);
        ImGui::SameLine(0.0f, 20.0f * style::uiScale);
    }

    void drawScope() {
        if (!showScope) { return; }
        float s = style::uiScale;
        ImGui::SetNextWindowSize(ImVec2(720.0f * s, 300.0f * s), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSizeConstraints(ImVec2(560.0f * s, 200.0f * s), ImVec2(FLT_MAX, FLT_MAX));
        bool open = true;
        std::string title = "MPX Scope (" + name + ")###_mpx_scope_win_" + name;
        if (ImGui::Begin(title.c_str(), &open, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
            ImGui::SetNextItemWidth(90.0f * s);
            if (ImGui::Combo(CONCAT("##_mpx_sig_", name), &scopeSignal, "MPX\0L\0R\0L+R\0L-R\0")) { saveSetting("scopeSignal", scopeSignal); }
            ImGui::SameLine();
            ImGui::SetNextItemWidth(100.0f * s);
            if (ImGui::Combo(CONCAT("##_mpx_time_", name), &scopeTime, "0.2 ms\0" "1 ms\0" "5 ms\0" "10 ms\0" "50 ms\0" "100 ms\0")) { saveSetting("scopeTime", scopeTime); }
            ImGui::SameLine();
            ImGui::Checkbox(CONCAT("Hold##_mpx_hold_", name), &scopeHold);
            ImGui::SameLine();
            ImGui::SetNextItemWidth(110.0f * s);
            if (ImGui::Combo(CONCAT("Persistence##_mpx_persist_", name), &scopePersist, "Off\0" "0.1 s\0" "0.3 s\0" "1 s\0" "Infinite\0")) {
                phosphor.clear();
                saveSetting("scopePersist", scopePersist);
            }

            MPXMeasurements meas;
            bool valid = chain.getMeasurements(meas);
            float full = MPX_DEVIATION / 1000.0;
            float audioMax = full - ((valid && meas.pilotPresent) ? meas.pilotKHz : 0.0f) + 0.05f;
            scopeReadout("+ Mod", valid, meas.posPeakKHz, full);
            scopeReadout("- Mod", valid, meas.negPeakKHz, full);
            scopeReadout("L", valid, meas.demodLKHz, audioMax);
            scopeReadout("R", valid, meas.demodRKHz, audioMax);
            ImGui::NewLine();
            drawScopeTrace();
        }
        scopeMin = ImGui::GetWindowPos();
        scopeMax = ImVec2(scopeMin.x + ImGui::GetWindowWidth(), scopeMin.y + ImGui::GetWindowHeight());
        ImGui::End();
        if (!open) {
            showScope = false;
            saveSetting("showScope", showScope);
        }
    }

    void drawScopeTrace() {
        const float times[MPX_SCOPE_TIMES] = { 0.0002f, 0.001f, 0.005f, 0.01f, 0.05f, 0.1f };
        const float range = 1.25f;   // +/- full scale, 1.0 = 75kHz

        ImVec2 size = ImGui::GetContentRegionAvail();
        if (size.x < 10.0f || size.y < 10.0f) { return; }
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        ImVec2 p1(p0.x + size.x, p0.y + size.y);
        ImGui::InvisibleButton(CONCAT("##_mpx_trace_", name), size);
        if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) { scopeHold = !scopeHold; }

        // Cells of 2 x 2 pixels or more keep the drawing light
        int cols = std::clamp<int>((int)(size.x / 2.0f), 1, 600);
        phosphor.resize(cols, std::clamp<int>((int)(size.y / 2.0f), 1, 200));
        if (scopeSignal != heldSignal || scopeTime != heldTime) { phosphor.clear(); }
        bool update = !scopeHold || scopeSignal != heldSignal || scopeTime != heldTime;

        // Fetch twice the time base and start at a rising zero crossing, for a steady picture
        int want = (int)(MPXStereo::scopeRate(scopeSignal) * times[scopeTime]);
        if (update) {
            scopeData.resize(2 * want);
            chain.stereo.getScope(scopeSignal, scopeData);
            int start = std::max<int>(0, (int)scopeData.size() - want);
            for (int i = start; i > 0; i--) {
                if (scopeData[i - 1] < 0.0f && scopeData[i] >= 0.0f) { start = i; break; }
            }
            heldSignal = scopeSignal;
            heldTime = scopeTime;

            // Time until a trace is invisible. 0 = off, negative = never
            const float persist[] = { 0.0f, 0.1f, 0.3f, 1.0f, -1.0f };
            float t = persist[scopePersist];
            if (t >= 0.0f) { phosphor.fade((t > 0.0f) ? expf(-2.8f * ImGui::GetIO().DeltaTime / t) : 0.0f); }

            // Each column covers the signal's range over its time, interpolated between samples
            int count = std::min<int>(want, (int)scopeData.size() - start);
            if (count >= 2) {
                const float* d = scopeData.data() + start;
                auto at = [&](double pos) {
                    int i = std::min<int>((int)pos, count - 2);
                    return d[i] + (float)(pos - i) * (d[i + 1] - d[i]);
                };
                auto toScreen = [&](float v) { return 0.5f - 0.5f * v / range; };
                double step = (double)(count - 1) / cols;
                for (int x = 0; x < cols; x++) {
                    double t0 = x * step, t1 = (x + 1) * step;
                    float lo = std::min(at(t0), at(t1)), hi = std::max(at(t0), at(t1));
                    for (int i = (int)t0 + 1; i < t1 && i < count; i++) {
                        lo = std::min(lo, d[i]);
                        hi = std::max(hi, d[i]);
                    }
                    phosphor.light(x, toScreen(hi), toScreen(lo));
                }
            }
        }

        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p0, p1, IM_COL32(0, 0, 0, 255));
        float mid = (p0.y + p1.y) * 0.5f;
        auto toY = [&](float v) { return mid - std::clamp(v / range, -1.0f, 1.0f) * size.y * 0.5f; };
        for (float v : { -1.0f, -0.5f, 0.0f, 0.5f, 1.0f }) {
            dl->AddLine(ImVec2(p0.x, toY(v)), ImVec2(p1.x, toY(v)), (fabsf(v) == 1.0f) ? IM_COL32(200, 60, 60, 200) : IM_COL32(80, 80, 80, 255));
            char label[16];
            snprintf(label, sizeof(label), levelPercent ? "%.0f%%" : "%.1fk", v * (levelPercent ? 100.0f : 75.0f));
            dl->AddText(ImVec2(p0.x + 3.0f, toY(v) - ImGui::GetTextLineHeight()), IM_COL32(150, 150, 150, 255), label);
        }
        // Red beyond +/-100%
        phosphor.draw(dl, p0, size, [&](float y) {
            return (fabsf(1.0f - 2.0f * y) * range > 1.0f) ? IM_COL32(255, 60, 60, 255) : IM_COL32(60, 200, 255, 255);
        });
        if (scopeHold) { dl->AddText(ImVec2(p1.x - 45.0f * style::uiScale, p0.y + 3.0f), IM_COL32(255, 180, 0, 255), "HOLD"); }
    }

    void drawWindow() {
        winVisible = false;
        if (!showWindow) { return; }

        float s = style::uiScale;
        ImGui::SetNextWindowSize(ImVec2(720.0f * s, 440.0f * s), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSizeConstraints(ImVec2(440.0f * s, 420.0f * s), ImVec2(FLT_MAX, FLT_MAX));

        bool open = true;
        std::string title = "MPX Spectrum (" + name + ")###_mpx_win_" + name;
        if (ImGui::Begin(title.c_str(), &open, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
            drawToolbar();

            // Spectrum on the left, level readouts on the right
            ImVec2 avail = ImGui::GetContentRegionAvail();
            float metersWidth = getMetersWidth();
            drawPlot(ImVec2(avail.x - metersWidth - ImGui::GetStyle().ItemSpacing.x, avail.y));
            ImGui::SameLine();
            drawMeters(metersWidth);
        }
        winMin = ImGui::GetWindowPos();
        winMax = ImVec2(winMin.x + ImGui::GetWindowWidth(), winMin.y + ImGui::GetWindowHeight());
        winVisible = true;
        ImGui::End();

        if (!open) {
            showWindow = false;
            saveSetting("showWindow", showWindow);
        }
    }

    void drawToolbar() {
        if (!enabled) {
            ImGui::TextDisabled("Module disabled");
            return;
        }

        ImGui::AlignTextToFramePadding();
        ImGui::Text("%.4f MHz", getFrequency() / 1e6);
        if (!followName.empty() && gui::waterfall.vfos.find(followName) != gui::waterfall.vfos.end()) {
            ImGui::SameLine();
            ImGui::TextDisabled("(following %s)", followName.c_str());
        }

        ImGui::SameLine();
        if (ImGui::Checkbox(CONCAT("Peak hold##_mpx_win_peak_", name), &peakHold)) {
            chain.resetPeak();
            saveSetting("peakHold", peakHold);
        }
        if (peakHold) {
            ImGui::SameLine();
            if (ImGui::SmallButton(CONCAT("Reset##_mpx_win_peak_reset_", name))) { chain.resetPeak(); }
        }

        // Record button (and elapsed time while recording), right aligned
        bool recording = chain.isRecording();
        float btnSize = ImGui::GetFrameHeight();
        float spacing = ImGui::GetStyle().ItemSpacing.x;
        char timeText[32] = "";
        if (recording) {
            uint64_t seconds = chain.getRecordedSamples() / (uint64_t)MPX_SAMPLERATE;
            snprintf(timeText, sizeof(timeText), "REC %02d:%02d:%02d", (int)(seconds / 3600), (int)((seconds / 60) % 60), (int)(seconds % 60));
        }
        float groupWidth = btnSize + (recording ? ImGui::CalcTextSize(timeText).x + spacing : 0.0f);
        float right = ImGui::GetWindowContentRegionMax().x;

        // Scale reminder, only when there's room for it
        ImGui::SameLine();
        const char* scaleNote = "0 dB = 75 kHz dev.";
        if (ImGui::GetCursorPosX() + ImGui::CalcTextSize(scaleNote).x + spacing <= right - groupWidth) {
            ImGui::TextDisabled("%s", scaleNote);
            ImGui::SameLine();
        }

        ImGui::SetCursorPosX(std::max<float>(ImGui::GetCursorPosX(), right - groupWidth));
        if (recording) {
            ImGui::TextColored(ImVec4(1.0f, 0.2f, 0.2f, 1.0f), "%s", timeText);
            ImGui::SameLine();
        }
        drawRecordButton(btnSize, recording);
    }

    void drawRecordButton(float size, bool recording) {
        bool canRecord = folderSelect.pathIsValid();
        bool disabled = !recording && !canRecord;
        ImVec2 pos = ImGui::GetCursorScreenPos();

        if (disabled) { style::beginDisabled(); }
        bool clicked = ImGui::Button(CONCAT("##_mpx_win_rec_", name), ImVec2(size, size));
        if (disabled) { style::endDisabled(); }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("%s", recording ? "Stop recording" : (canRecord ? "Record MPX" : "Recording folder is not valid"));
        }

        // Red circle to record, red square to stop
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 center(pos.x + size * 0.5f, pos.y + size * 0.5f);
        ImU32 col = disabled ? IM_COL32(150, 60, 60, 255) : IM_COL32(230, 40, 40, 255);
        if (recording) {
            float h = size * 0.25f;
            dl->AddRectFilled(ImVec2(center.x - h, center.y - h), ImVec2(center.x + h, center.y + h), col, size * 0.05f);
        }
        else {
            dl->AddCircleFilled(center, size * 0.3f, col);
        }

        if (clicked) {
            if (recording) {
                chain.stopRecording();
            }
            else {
                startRecording();
            }
        }
    }

    float getMetersWidth() {
        ImGui::SetWindowFontScale(MPX_METER_FONT_SCALE);
        float valueWidth = ImGui::CalcTextSize("-00.0 dBr").x;
        ImGui::SetWindowFontScale(1.0f);
        float rowWidth = ImGui::CalcTextSize("Pilot freq  00.0000 kHz").x;
        float labelWidth = ImGui::CalcTextSize("Deviation (1 s peak)").x;
        return std::max<float>(std::max<float>(valueWidth, rowWidth), labelWidth) + 8.0f * style::uiScale;
    }

    // Label on the left, value right aligned in the meters column
    void meterRow(float width, const char* label, const ImVec4& col, const char* fmt, ...) {
        char buf[64];
        va_list args;
        va_start(args, fmt);
        vsnprintf(buf, sizeof(buf), fmt, args);
        va_end(args);

        // Inside a group, SameLine() offsets are relative to the group's left edge
        ImGui::TextDisabled("%s", label);
        ImGui::SameLine(width - ImGui::CalcTextSize(buf).x);
        ImGui::TextColored(col, "%s", buf);
    }

    // Formats a deviation level in kHz, or in percent where 100% = 75kHz. Subcarrier levels get an extra decimal in kHz
    static void formatLevel(char* buf, size_t len, float khz, bool percent, bool subcarrier) {
        if (percent) {
            snprintf(buf, len, "%.1f %%", 100.0f * khz / (MPX_DEVIATION / 1000.0f));
        }
        else {
            snprintf(buf, len, subcarrier ? "%.2f kHz" : "%.1f kHz", khz);
        }
    }

    void meterValue(const ImVec4& col, const char* text) {
        ImGui::SetWindowFontScale(MPX_METER_FONT_SCALE);
        ImGui::TextColored(col, "%s", text);
        ImGui::SetWindowFontScale(1.0f);
    }

    // Peak deviation on one side of the carrier, with its max hold in the tooltip
    void signedPeakRow(float width, const char* label, bool valid, float khz, float maxKHz) {
        if (!valid) {
            meterRow(width, label, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled), "--");
            return;
        }
        char buf[64];
        formatLevel(buf, sizeof(buf), khz, levelPercent, false);
        bool over = khz > MPX_DEVIATION / 1000.0;
        meterRow(width, label, over ? ImVec4(1.0f, 0.2f, 0.2f, 1.0f) : ImGui::GetStyleColorVec4(ImGuiCol_Text), "%s", buf);
        if (ImGui::IsItemHovered()) {
            formatLevel(buf, sizeof(buf), maxKHz, levelPercent, false);
            ImGui::SetTooltip("Instant peak over 1 s, from the mean carrier\nMax since reset: %s", buf);
        }
    }

    void drawMeters(float width) {
        MPXMeasurements meas;
        bool valid = enabled && chain.getMeasurements(meas);
        ImVec4 normalCol = ImGui::GetStyleColorVec4(ImGuiCol_Text);
        ImVec4 dimCol = ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);
        ImVec4 warnCol = ImVec4(1.0f, 0.65f, 0.0f, 1.0f);
        ImVec4 overCol = ImVec4(1.0f, 0.2f, 0.2f, 1.0f);
        float maxDev = MPX_DEVIATION / 1000.0;
        char buf[64];

        ImGui::BeginGroup();
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, 2.0f * style::uiScale));

        // MPX power (ITU-R BS.412), 60s average with a 1s short term value
        if (valid && meas.powerSeconds < 59.95f) {
            ImGui::TextDisabled("MPX power (%.0f s)", meas.powerSeconds);
        }
        else {
            ImGui::TextDisabled("MPX power (60 s)");
        }
        if (valid) { snprintf(buf, sizeof(buf), "%+.1f dBr", meas.powerDBr); }
        meterValue(valid ? ((meas.powerDBr > mpxLimitDBr) ? warnCol : normalCol) : dimCol, valid ? buf : "--.- dBr");
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("MPX power (ITU-R BS.412): 0 dBr = power of a sine at \xC2\xB1" "19 kHz deviation\n"
                              "Amber above the %+.1f dBr limit (set in the menu)", mpxLimitDBr);
        }
        if (valid) {
            meterRow(width, "1 s", dimCol, "%+.1f dBr", meas.powerShortDBr);
        }
        else {
            meterRow(width, "1 s", dimCol, "--.- dBr");
        }

        ImGui::Spacing();

        // Peak deviation over 1s with max hold
        const char* noLevel = levelPercent ? "--.- %" : "--.- kHz";
        ImGui::TextDisabled(devBandLimited ? "Deviation (1 s, 60k)" : "Deviation (1 s peak)");
        if (valid) { formatLevel(buf, sizeof(buf), meas.peakDevKHz, levelPercent, false); }
        meterValue(valid ? ((meas.peakDevKHz > maxDev) ? overCol : normalCol) : dimCol, valid ? buf : noLevel);
        if (valid) {
            formatLevel(buf, sizeof(buf), meas.maxDevKHz, levelPercent, false);
            meterRow(width, "Max", (meas.maxDevKHz > maxDev) ? overCol : dimCol, "%s", buf);
        }
        else {
            meterRow(width, "Max", dimCol, "%s", noLevel);
        }

        signedPeakRow(width, "Peak +", valid, meas.posPeakKHz, meas.maxPosKHz);
        signedPeakRow(width, "Peak -", valid, meas.negPeakKHz, meas.maxNegKHz);

        ImGui::Spacing();
        ImGui::Separator();

        // Carrier offset from the nominal channel frequency (the nearest 100 kHz)
        if (valid) {
            double tuned = getFrequency();
            double nominal = std::round(tuned / MPX_CHANNEL_RASTER) * MPX_CHANNEL_RASTER;
            meterRow(width, "Carrier", normalCol, "%+.0f Hz", (tuned - nominal) + meas.carrierHz);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Carrier offset from %.1f MHz, 1 s average\n"
                                  "Includes the SDR's clock error (1 ppm = %.0f Hz here): calibrate it first",
                                  nominal / 1e6, nominal / 1e6);
            }
            meterRow(width, "Carrier avg", normalCol, "%+.0f Hz", (tuned - nominal) + meas.carrierAvgHz);
            if (ImGui::IsItemHovered()) {
                int t = (int)meas.carrierAvgSeconds;
                ImGui::SetTooltip("Average since the last reset or retune: %02d:%02d:%02d", t / 3600, (t / 60) % 60, t % 60);
            }
        }
        else {
            meterRow(width, "Carrier", dimCol, "--");
        }

        // Signal quality: the peak readings are only reliable on a clean signal. A narrow IF filter turns FM into
        // amplitude variation that counts as noise, so below full width the value is only a lower limit
        float cnr = chain.getCnrDb();
        if (valid && !std::isnan(cnr)) {
            bool fullWidth = (bandwidth >= MPX_CNR_MIN_BANDWIDTH);
            ImVec4 col = !fullWidth ? dimCol : (cnr >= MPX_CNR_GOOD) ? normalCol : ImVec4(1.0f, 0.7f, 0.0f, 1.0f);
            meterRow(width, "CNR", col, !fullWidth || cnr >= MPX_CNR_CEILING ? "> %.0f dB" : "%.0f dB", cnr);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Carrier to noise ratio in the IF bandwidth, best of the last 3 s\n"
                                  "Multipath and interference count as noise\nBelow %.0f dB the peak readings are high\n"
                                  "Set the IF bandwidth to 350 kHz for an accurate value", MPX_CNR_GOOD);
            }
        }
        else {
            meterRow(width, "CNR", dimCol, "--");
        }

        ImGui::Spacing();
        ImGui::Separator();

        // Subcarrier levels, with the other unit in the tooltip
        char alt[64];
        if (valid && meas.pilotPresent) {
            formatLevel(buf, sizeof(buf), meas.pilotKHz, levelPercent, true);
            meterRow(width, "Pilot", normalCol, "%s", buf);
            if (ImGui::IsItemHovered()) {
                formatLevel(alt, sizeof(alt), meas.pilotKHz, !levelPercent, true);
                ImGui::SetTooltip("19 kHz pilot: %s", alt);
            }
        }
        else {
            meterRow(width, "Pilot", dimCol, "%s", valid ? "none" : noLevel);
        }

        // Pilot frequency (ITU-R BS.450: 19 kHz +/-2 Hz)
        ImVec4 goodCol = ImVec4(0.3f, 0.85f, 0.3f, 1.0f);
        if (valid && meas.pilotPresent) {
            float err = meas.pilotFreqHz - (float)MPX_PILOT_FREQ;
            float absErr = fabsf(err);
            meterRow(width, "Pilot freq", (absErr > MPX_PILOT_BAD_HZ) ? overCol : ((absErr > MPX_PILOT_WARN_HZ) ? warnCol : goodCol),
                     "%.4f kHz", meas.pilotFreqHz / 1000.0f);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("19 kHz pilot frequency: %.2f Hz (%+.2f Hz)\n"
                                  "ITU-R BS.450: 19 kHz \xC2\xB1%.0f Hz. Red beyond \xC2\xB1%.0f Hz\n"
                                  "Relative to the SDR's clock: correct its ppm error for an exact reading (1 ppm = 0.019 Hz)",
                                  meas.pilotFreqHz, err, MPX_PILOT_WARN_HZ, MPX_PILOT_BAD_HZ);
            }
        }
        else {
            meterRow(width, "Pilot freq", dimCol, "--");
        }
        if (valid && meas.rdsPresent) {
            formatLevel(buf, sizeof(buf), meas.rdsKHz, levelPercent, true);
            meterRow(width, "RDS", normalCol, "%s", buf);
            if (ImGui::IsItemHovered()) {
                formatLevel(alt, sizeof(alt), meas.rdsKHz, !levelPercent, true);
                ImGui::SetTooltip("57 kHz RDS: %s\nIn-band SNR %.1f dB", alt, meas.rdsSnrDb);
            }
        }
        else if (valid && meas.rdsWeak) {
            // Weak: a 5s estimate, marked as approximate
            char lvl[32];
            formatLevel(lvl, sizeof(lvl), meas.rdsKHz, levelPercent, true);
            snprintf(buf, sizeof(buf), "~%s", lvl);
            meterRow(width, "RDS", warnCol, "%s", buf);
            if (ImGui::IsItemHovered()) {
                formatLevel(alt, sizeof(alt), meas.rdsKHz, !levelPercent, true);
                ImGui::SetTooltip("Weak RDS: %s, approximately (about \xC2\xB1%.0f%%)\n"
                                  "In-band SNR %.1f dB, level averaged over 5 s",
                                  alt, std::max<float>(1.0f, meas.rdsUncertaintyPct), meas.rdsSnrDb);
            }
        }
        else if (valid && meas.rdsDetected) {
            meterRow(width, "RDS", warnCol, "weak");
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("RDS is present but too weak to measure its level\nIn-band SNR about %.1f dB", meas.rdsSnrDb);
            }
        }
        else {
            meterRow(width, "RDS", dimCol, "%s", valid ? "none" : noLevel);
        }

        // RDS carrier locked to the 3rd harmonic of the pilot (only meaningful with both present)
        if (valid && meas.pilotPresent && meas.rdsPresent && meas.lockValid) {
            // EN 50067: in phase or quadrature, within +/-10 degrees
            float offset = fabsf(meas.lockPhaseDeg);
            bool inTolerance = (std::min<float>(offset, fabsf(90.0f - offset)) <= 10.0f);
            if (meas.locked) {
                meterRow(width, "RDS lock", inTolerance ? goodCol : warnCol, "Yes %+.0f\xC2\xB0", meas.lockPhaseDeg);
            }
            else {
                meterRow(width, "RDS lock", warnCol, "No");
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("RDS 57 kHz carrier vs 3rd harmonic of the 19 kHz pilot\n"
                                  "Phase: %+.1f\xC2\xB0 (EN 50067: 0\xC2\xB0 or 90\xC2\xB0, \xC2\xB1" "10\xC2\xB0)\n"
                                  "Stability: %.3f over %.0f s (locked above %.2f)",
                                  meas.lockPhaseDeg, meas.lockCoherence, meas.lockSeconds, MPX_LOCK_MIN_COHERENCE);
            }
        }
        else if (valid && meas.pilotPresent && meas.rdsDetected) {
            // Not yet enough data, or RDS too weak for a trustworthy phase
            meterRow(width, "RDS lock", dimCol, "--");
            if (!meas.rdsPresent && ImGui::IsItemHovered()) { ImGui::SetTooltip("RDS is too weak to check its phase lock"); }
        }
        else {
            meterRow(width, "RDS lock", dimCol, "%s", valid ? "n/a" : "--");
        }

        ImGui::PopStyleVar();
        ImGui::Spacing();
        if (ImGui::SmallButton(CONCAT("Reset##_mpx_meas_reset_", name))) { chain.resetMeasurements(); }

        ImGui::EndGroup();
    }

    void drawPlot(ImVec2 size) {
        float s = style::uiScale;
        ImVec2 pos = ImGui::GetCursorScreenPos();
        if (size.x < 50.0f * s || size.y < 50.0f * s) { return; }

        ImGui::InvisibleButton(CONCAT("##_mpx_plot_", name), size);
        bool hovered = ImGui::IsItemHovered();
        ImDrawList* dl = ImGui::GetWindowDrawList();

        // Plot area with room for the axis labels
        float textH = ImGui::GetTextLineHeight();
        ImVec2 pMin(pos.x + ImGui::CalcTextSize("-100").x + 6.0f * s, pos.y + textH * 0.5f);
        ImVec2 pMax(pos.x + size.x - 10.0f * s, pos.y + size.y - textH - 4.0f * s);
        float pw = pMax.x - pMin.x;
        float ph = pMax.y - pMin.y;
        if (pw < 10.0f || ph < 10.0f) { return; }

        ImU32 textCol = ImGui::GetColorU32(ImGuiCol_Text);
        ImU32 gridCol = ImGui::GetColorU32(ImGuiCol_Text, 0.15f);
        ImU32 markerCol = IM_COL32(255, 200, 0, 150);
        ImU32 avgCol = IM_COL32(0, 200, 255, 255);
        ImU32 avgFillCol = IM_COL32(0, 200, 255, 51);
        ImU32 peakCol = IM_COL32(255, 120, 60, 200);

        dl->AddRectFilled(pMin, pMax, ImGui::GetColorU32(ImGuiCol_FrameBg));

        double span = maxFreq * 1000.0;
        float dbRange = std::max<float>(dbMax - dbMin, 1.0f);
        auto fToX = [&](double f) { return pMin.x + (float)(f / span) * pw; };
        auto dbToY = [&](float db) { return std::clamp<float>(pMax.y - ((db - dbMin) / dbRange) * ph, pMin.y, pMax.y); };

        // Level grid
        char buf[64];
        float dbStep = (dbRange > 100.0f) ? 20.0f : 10.0f;
        for (float db = ceilf(dbMin / dbStep) * dbStep; db <= dbMax + 0.01f; db += dbStep) {
            float y = dbToY(db);
            dl->AddLine(ImVec2(pMin.x, y), ImVec2(pMax.x, y), gridCol);
            snprintf(buf, sizeof(buf), "%.0f", db);
            ImVec2 ts = ImGui::CalcTextSize(buf);
            dl->AddText(ImVec2(pMin.x - ts.x - 4.0f * s, y - ts.y * 0.5f), textCol, buf);
        }

        // Frequency grid
        double fStep = (span > 50000.0) ? 10000.0 : 5000.0;
        for (double f = 0.0; f <= span + 1.0; f += fStep) {
            float x = fToX(f);
            dl->AddLine(ImVec2(x, pMin.y), ImVec2(x, pMax.y), gridCol);
            snprintf(buf, sizeof(buf), "%.0fk", f / 1000.0);
            ImVec2 ts = ImGui::CalcTextSize(buf);
            dl->AddText(ImVec2(std::min<float>(x - ts.x * 0.5f, pMax.x - ts.x), pMax.y + 2.0f * s), textCol, buf);
        }

        // Markers for the well known MPX components
        dl->PushClipRect(pMin, pMax, true);
        for (auto const& m : MPX_MARKERS) {
            if (m.freq > span) { continue; }
            float x = fToX(m.freq);
            for (float y = pMin.y; y < pMax.y; y += 6.0f * s) {
                dl->AddLine(ImVec2(x, y), ImVec2(x, std::min<float>(y + 3.0f * s, pMax.y)), markerCol);
            }
            dl->AddText(ImVec2(x + 3.0f * s, pMin.y + 2.0f * s), markerCol, m.label);
        }

        // Traces
        bool haveSpectrum = enabled && chain.getSpectrum(avgSpec, peakSpec);
        if (haveSpectrum) {
            // Shade below the average trace, like the main SDR++ spectrum, then draw the lines on top
            computeTrace(avgSpec, pMin, pw, span, dbToY);
            for (auto const& p : tracePoints) {
                dl->AddLine(ImVec2(p.x, p.y), ImVec2(p.x, pMax.y), avgFillCol);
            }
            if (peakHold) {
                computeTrace(peakSpec, pMin, pw, span, dbToY);
                dl->AddPolyline(tracePoints.data(), (int)tracePoints.size(), peakCol, 0, s);
                computeTrace(avgSpec, pMin, pw, span, dbToY);
            }
            dl->AddPolyline(tracePoints.data(), (int)tracePoints.size(), avgCol, 0, s);
        }
        else {
            const char* msg = enabled ? "No signal" : "Module disabled";
            ImVec2 ts = ImGui::CalcTextSize(msg);
            dl->AddText(ImVec2(pMin.x + (pw - ts.x) * 0.5f, pMin.y + (ph - ts.y) * 0.5f), textCol, msg);
        }

        // Warnings about conditions that affect the readings, at the bottom left of the plot
        std::vector<std::string> warnings = getWarnings();
        float wy = pMax.y - 4.0f * s;
        for (auto it = warnings.rbegin(); it != warnings.rend(); it++) {
            wy -= textH;
            dl->AddText(ImVec2(pMin.x + 6.0f * s, wy), IM_COL32(255, 200, 0, 255), it->c_str());
        }

        // Cursor readout
        ImVec2 mouse = ImGui::GetMousePos();
        if (hovered && haveSpectrum && mouse.x >= pMin.x && mouse.x <= pMax.x && mouse.y >= pMin.y && mouse.y <= pMax.y) {
            int bins = avgSpec.size();
            double binHz = MPX_SAMPLERATE / (double)(2 * (bins - 1));
            double f = ((mouse.x - pMin.x) / pw) * span;
            int bin = std::clamp<int>((int)std::round(f / binHz), 0, bins - 1);
            dl->AddLine(ImVec2(mouse.x, pMin.y), ImVec2(mouse.x, pMax.y), ImGui::GetColorU32(ImGuiCol_Text, 0.5f));

            ImGui::BeginTooltip();
            ImGui::Text("%.2f kHz", (bin * binHz) / 1000.0);
            ImGui::Text("Avg:  %.1f dB", toDB(avgSpec[bin]));
            if (peakHold) { ImGui::Text("Peak: %.1f dB", toDB(peakSpec[bin])); }
            ImGui::EndTooltip();
        }
        dl->PopClipRect();

        dl->AddRect(pMin, pMax, gridCol);
    }

    // Fills tracePoints with one point per pixel column
    template <class F>
    void computeTrace(const std::vector<float>& spec, ImVec2 pMin, float pw, double span, F dbToY) {
        int bins = spec.size();
        double binHz = MPX_SAMPLERATE / (double)(2 * (bins - 1));
        int width = (int)pw;
        tracePoints.resize(width + 1);

        // Show the highest bin within each pixel column so narrow carriers (pilot) never disappear
        for (int px = 0; px <= width; px++) {
            int b0 = std::clamp<int>((int)((span * px / width) / binHz), 0, bins - 1);
            int b1 = std::clamp<int>((int)((span * (px + 1) / width) / binHz), b0, bins - 1);
            float p = spec[b0];
            for (int b = b0 + 1; b < b1; b++) { p = std::max<float>(p, spec[b]); }
            tracePoints[px] = ImVec2(pMin.x + px, dbToY(toDB(p)));
        }
    }

    static float toDB(float p) {
        return 10.0f * log10f(std::max<float>(p, 1e-20f));
    }

    std::string name;
    std::string root;
    bool enabled = true;

    // DSP
    VFOManager::VFO* vfo = NULL;
    MPXChain chain;

    // Audio output
    bool audioOutput = false;
    bool audioRunning = false;
    dsp::stream<dsp::stereo_t> audioIn;
    dsp::multirate::RationalResampler<dsp::stereo_t> audioResamp;
    SinkManager::Stream audioStream;
    EventHandler<float> audioSrHandler;

    // Settings
    std::string followName = "Radio";
    double bandwidth = MPX_DEFAULT_BANDWIDTH;
    bool showWindow = true;
    bool showScope = false;
    bool scopeHold = false;
    int scopeSignal = 0;
    int scopeTime = 3;
    int heldSignal = -1, heldTime = -1;
    int scopePersist = 2;
    MPXPhosphor phosphor;
    std::vector<float> scopeData;
    ImVec2 scopeMin, scopeMax;
    int avgMs = 100;
    int fftSizeIndex = 1;
    float maxFreq = 96.0f;
    float dbMin = -100.0f;
    float dbMax = 0.0f;
    bool peakHold = false;
    bool levelPercent = false;
    float mpxLimitDBr = 0.0f;
    bool devBandLimited = false;
    int devResponseId = MPX_DEV_RESPONSE_DEFAULT;
    FolderSelect folderSelect;
    OptionList<std::string, wav::SampleType> sampleTypes;
    int sampleTypeId = 0;

    // GUI state
    OptionList<std::string, std::string> followList;
    int followId = 0;
    std::vector<float> avgSpec;
    std::vector<float> peakSpec;
    std::vector<ImVec2> tracePoints;
    bool winVisible = false;
    ImVec2 winMin;
    ImVec2 winMax;
    bool mouseCaptured = false;
    double measFreq = 0.0;
    double measBandwidth = 0.0;
    double eqRate = 0.0;
    float eqRippleDb = 0.0f;
    bool eqActive = false;

    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;
    EventHandler<ImGui::WaterFall::InputHandlerArgs> inputHandler;
};

MOD_EXPORT void _INIT_() {
    // Create default recording directory
    std::string root = (std::string)core::args["root"];
    if (!std::filesystem::exists(root + "/recordings")) {
        flog::warn("Recordings directory does not exist, creating it");
        if (!std::filesystem::create_directory(root + "/recordings")) {
            flog::error("Could not create recordings directory");
        }
    }
    json def = json({});
    config.setPath(root + "/mpx_analyzer_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new MPXAnalyzerModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(ModuleManager::Instance* instance) {
    delete (MPXAnalyzerModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
