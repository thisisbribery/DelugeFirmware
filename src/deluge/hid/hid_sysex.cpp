#include "hid/hid_sysex.h"
#include "drivers/usb/usb_audio.h"
#include "dsp/drum_synth/drum_synth.h"
#include "dsp/oscillators/bribersaw.h"
#include "dsp/oscillators/chip.h"
#include "extern.h"
#include "gui/colour/rgb.h"
#include "gui/context_menu/context_menu.h"
#include "gui/l10n/l10n.h"
#include "gui/l10n/language.h"
#include "gui/menu_item/horizontal_menu.h"
#include "gui/menu_item/menu_item.h"
#include "gui/menu_item/multi_range.h"
#include "gui/menu_item/sample/start_offset.h"
#include "gui/menu_item/selection.h"
#include "gui/menu_item/submenu.h"
#include "gui/menu_item/tb303/settings.h"
#include "gui/menu_item/usb/audio.h"
#include "gui/menu_item/value_scaling.h"
#include "gui/ui/browser/browser.h"
#include "gui/ui/browser/sample_browser.h"
#include "gui/ui/keyboard/keyboard_screen.h"
#include "gui/ui/menus.h"
#include "gui/ui/sample_marker_editor.h"
#include "gui/ui/sound_editor.h"
#include "gui/ui/ui.h"
#include "gui/ui_timer_manager.h"
#include "gui/views/arranger_view.h"
#include "gui/views/audio_clip_view.h"
#include "gui/views/automation_view.h"
#include "gui/views/instrument_clip_view.h"
#include "gui/views/link_clips.h"
#include "gui/views/performance_view.h"
#include "gui/views/session_view.h"
#include "gui/views/view.h"
#include "gui/waveform/waveform_basic_navigator.h"
#include "gui/waveform/waveform_render_data.h"
#include "gui/waveform/waveform_renderer.h"
#include "hid/bribes_version.h"
#include "hid/button.h"
#include "hid/buttons.h"
#include "hid/display/oled.h"
#include "hid/display/seven_segment.h"
#include "hid/encoders.h"
#include "hid/glass_buttons.h"
#include "io/midi/midi_device.h"
#include "io/midi/midi_engine.h"
#include "io/midi/sysex.h"
#include "memory/general_memory_allocator.h"
#include "model/clip/audio_clip.h"
#include "model/clip/clip.h"
#include "model/clip/clip_instance.h"
#include "model/clip/instrument_clip.h"
#include "model/drum/drum.h"
#include "model/instrument/kit.h"
#include "model/instrument/midi_instrument.h"
#include "model/note/note_row.h"
#include "model/output.h"
#include "model/sample/sample.h"
#include "model/sample/sample_cache.h"
#include "model/sample/sample_holder_for_voice.h"
#include "model/song/clip_iterators.h"
#include "model/song/song.h"
#include "model/sync.h"
#include "model/voice/voice.h"
#include "model/voice/voice_sample.h"
#include "modulation/midi/midi_param.h"
#include "modulation/midi/midi_param_collection.h"
#include "modulation/patch/patch_cable_set.h"
#include "playback/mode/arrangement.h"
#include "playback/mode/session.h"
#include "playback/playback_handler.h"
#include "processing/audio_output.h"
#include "processing/engines/audio_engine.h"
#include "processing/engines/cpu_meter.h"
#include "processing/sound/bribe_schema.h"
#include "processing/sound/drum_synth_params.h"
#include "processing/sound/share_link.h"
#include "processing/sound/sound_drum.h"
#include "processing/sound/sound_instrument.h"
#include "storage/audio/audio_file.h"
#include "storage/audio/audio_file_holder.h"
#include "storage/file_item.h"
#include "storage/flash_storage.h"
#include "storage/multi_range/multisample_range.h"
#include "storage/wave_table/wave_table.h"
#include "util/comparison.h"
#include "util/d_stringbuf.h"
#include "util/functions.h"
#include "util/pack.h"
#include <algorithm>
#include <cmath>
#include <cstring>

MIDICable* midiDisplayCable = nullptr;
int32_t midiDisplayUntil = 0;
uint8_t* oledDeltaImage = nullptr;
bool oledDeltaForce = true;

// Companion screen state (see hid_sysex.h). Kept apart from the display mirror so both can run at once.
// The USB BUS menu (menus.cpp), so Glass can refresh it when it sets a track's bus
extern deluge::gui::menu_item::usb::TrackBus usbTrackBusMenu;

namespace {
using deluge::dsp::drum_synth::Engine;

/// The open menu as a horizontal menu (OLED with Horizontal Menus on), else nullptr. There the select knob edits the
/// focused setting in place, and the tablet sees that setting as a value level of its own.
deluge::gui::menu_item::HorizontalMenu* openHorizontalMenu() {
	if (getCurrentUI() != &soundEditor) {
		return nullptr;
	}
	MenuItem* item = soundEditor.getCurrentMenuItem();
	if (item == nullptr || !item->isSubmenu()) {
		return nullptr;
	}
	auto* list = static_cast<deluge::gui::menu_item::Submenu*>(item);
	if (list->renderingStyle() != deluge::gui::menu_item::Submenu::HORIZONTAL) {
		return nullptr; // Only a HorizontalMenu draws horizontally
	}
	return static_cast<deluge::gui::menu_item::HorizontalMenu*>(list);
}

/// The setting whose value the select knob is editing: in a horizontal menu its focused setting (none when that is
/// a submenu), else the open item
MenuItem* menuEditedItem() {
	if (auto* across = openHorizontalMenu()) {
		MenuItem* focused = across->companionFocused();
		return (focused != nullptr && !focused->isSubmenu()) ? focused : nullptr;
	}
	return soundEditor.getCurrentMenuItem();
}

/// Turn the select knob for the tablet: exact steps (a horizontal menu otherwise speeds up turns close together)
void companionSelectTurn(int32_t turn) {
	turn = std::clamp<int32_t>(turn, -63, 63);
	if (turn == 0) {
		return;
	}
	if (openHorizontalMenu() != nullptr) {
		deluge::gui::menu_item::HorizontalMenu::companionResetAcceleration();
	}
	soundEditor.selectEncoderAction(static_cast<int8_t>(turn));
}

MIDICable* midiStateCable = nullptr;
uint32_t midiStateUntil = 0;
uint8_t stateSeq = 0;

constexpr int32_t kStateNameMax = 24;
constexpr int32_t kStateMaxRows = 64;
constexpr uint8_t kStateVersion = 0;
constexpr uint8_t kStateHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x42};
constexpr uint8_t kRowsHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x43};
constexpr uint8_t kTextHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x44};
constexpr int32_t kTextMax = 40;
constexpr uint8_t kPickerHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x45};
constexpr int32_t kPickerMaxOptions = 32;
constexpr int32_t kPickerNameMax = 20;
constexpr uint8_t kBrowserHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x46};
constexpr uint8_t kBrowserSelHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x47};
constexpr int32_t kBrowserWindow = 48; ///< Items sent around the selected one
constexpr int32_t kBrowserNameMax = 24;

/// FEATURES (0x5D), once per subscription: version, then the feature level, so Glass knows how this firmware numbers
/// its lists (Glass reads the LPF mode and osc type by number, and new ones went in the middle). A page from before
/// it ignores it; a firmware from before it sends none, and Glass works the layout out from what it sees.
/// Level 1 (the first build that sends it): LPF modes 12DB 24DB DRIVE BROPHET BRUNO106 BROOG CHIP BRASH101 SVF-B
/// SVF-N (then OFF); osc types up to BRIBERSAW, CHIP, then SAMPLE DX7 DRUM_SYNTH INPUT_L INPUT_R INPUT_STEREO.
/// Raise it when a list Glass numbers changes order.
constexpr uint8_t kFeaturesHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x5D};
/// Level 3: takes the button row (host 33), sends SHOW MIXER (0x60), and the Bribeluge version (three numbers) after
/// the level here. Level 4: puts CCs on a MIDI track's gold knobs (hosts 34, 35). (2 and 3 were test builds.)
constexpr uint8_t kFeatureLevel = 4;

/// SHOW MIXER (0x60), when LEVEL/PAN + KEYBOARD asks for it: version, 1 open the mixer page or 0 close it
constexpr uint8_t kShowMixerHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x60};
int32_t pendingShowMixer = -1;
bool featuresSent = false;

// Engine codes: a drum_synth::Engine number (0 up, append-only, saved with sounds), or one of these
constexpr uint8_t kCodeTb303 = 0x7A;
constexpr uint8_t kCodeDelugeSynth = 0x7B; ///< Subtractive, FM or ringmod oscillators: synthMode says which
constexpr uint8_t kCodeDx7 = 0x7C;
constexpr uint8_t kCodeMidiOrGate = 0x7D;
constexpr uint8_t kCodeSample = 0x7E;
constexpr uint8_t kCodeNone = 0x7F;

// Last bytes sent, without the sequence number, to spot changes. Length 0 = nothing sent yet.
uint8_t lastState[96];
int32_t lastStateLen = 0;
uint8_t lastRows[kStateMaxRows + 2];
int32_t lastRowsLen = 0;
uint8_t lastText[5 * (kTextMax + 1) + 2];
int32_t lastTextLen = 0;
char oledPopupText[kTextMax + 1] = {}; ///< The OLED's popup, in OLED mode

using deluge::l10n::kNumStrings;
namespace l10n_built_in = deluge::l10n::built_in;

/// Which l10n string this text is, only when that's certain, else -1 (the text is then shown as it is, never
/// guessed). Certain means: a recent lookup returned exactly this text for that string (identical texts share
/// storage, so the lookup says which one was meant), or, with scanUnique, only one string uses this storage.
int16_t resolveString(std::string_view text, bool scanUnique) {
	if (text.empty()) {
		return -1;
	}
	const int32_t recent = deluge::l10n::recentLookupOf(text);
	if (recent >= 0) {
		return recent;
	}
	if (!scanUnique) {
		return -1;
	}
	int16_t found = -1;
	for (size_t i = 1; i < kNumStrings; i++) {
		const auto id = static_cast<deluge::l10n::String>(i);
		const auto seg = l10n_built_in::seven_segment.get(id);
		const auto eng = l10n_built_in::english.get(id);
		const bool same = (seg.has_value() && seg->data() == text.data() && seg->size() == text.size())
		                  || (eng.has_value() && eng->data() == text.data() && eng->size() == text.size());
		if (same) {
			if (found >= 0) {
				return -1; // Shared by two strings: can't be sure which
			}
			found = i;
		}
	}
	return found;
}

std::string_view englishFor(std::string_view text, int16_t stringIndex) {
	if (stringIndex <= 0) {
		return text;
	}
	return deluge::l10n::getView(l10n_built_in::english, static_cast<deluge::l10n::String>(stringIndex));
}

uint8_t engineCode(Sound* sound) {
	if (sound == nullptr) {
		return kCodeNone;
	}
	if (sound->getSynthMode() == SynthMode::TB303) {
		return kCodeTb303;
	}
	const Source& source = sound->sources[0];
	switch (source.oscType) {
	case OscType::DRUM_SYNTH:
		return static_cast<uint8_t>(source.drumPatch().engine()) & 0x7F;
	case OscType::DX7:
		return kCodeDx7;
	case OscType::SAMPLE:
		return kCodeSample;
	default:
		return kCodeDelugeSynth;
	}
}

/// Which of its kind an engine is: BRIBERING's model, or 1 for 303 V2 (Glass before v66 ignores it on a 303)
uint8_t engineSubCode(Sound* sound) {
	if (sound != nullptr && sound->isTb303()) {
		return sound->tb303V2 ? 1 : 0;
	}
	if (sound == nullptr || sound->sources[0].oscType != OscType::DRUM_SYNTH) {
		return 0;
	}
	const auto& patch = sound->sources[0].drumPatch();
	if (patch.engine() == Engine::RINGS) {
		return patch.get(deluge::dsp::drum_synth::Patch::RINGS_MODEL) & 0x7F;
	}
	return 0;
}

uint8_t drumCode(Drum* drum) {
	if (drum == nullptr) {
		return kCodeNone;
	}
	if (drum->type != DrumType::SOUND) {
		return kCodeMidiOrGate;
	}
	return engineCode(static_cast<SoundDrum*>(drum));
}

/// Append a length byte and up to kStateNameMax printable ASCII characters
int32_t putName(uint8_t* out, char const* name) {
	int32_t n = 0;
	if (name != nullptr) {
		while (n < kStateNameMax && name[n] != '\0') {
			const char c = name[n];
			out[1 + n] = (c >= 0x20 && c <= 0x7E) ? c : c == '\n' ? ' ' : '?';
			n++;
		}
	}
	out[0] = n;
	return n + 1;
}

/// Append a length byte and up to kTextMax printable ASCII characters
int32_t putText(uint8_t* out, std::string_view text) {
	int32_t n = 0;
	for (; n < kTextMax && n < static_cast<int32_t>(text.size()) && text[n] != '\0'; n++) {
		const char c = text[n];
		out[1 + n] = (c >= 0x20 && c <= 0x7E) ? c : c == '\n' ? ' ' : '?';
	}
	out[0] = n;
	return n + 1;
}

/// The TEXT body: version, flags (1 = popup showing), then length-prefixed main text as shown, its English, popup
/// text, its English, and the English name of the menu item being edited
int32_t buildText(uint8_t* out) {
	int16_t mainIndex = -1;
	int16_t popupIndex = -1;
	std::string_view mainText;
	std::string_view popupText;
	DEF_STACK_STRING_BUF(itemValue, kTextMax + 1);
	if (display->have7SEG()) {
		auto* seg = static_cast<deluge::hid::display::SevenSegment*>(display);
		mainText = seg->companionMainText(mainIndex);
		popupText = seg->companionPopupText(popupIndex);
	}
	else if (display->hasPopup()) {
		popupText = oledPopupText; // OLED mode: its text is English already
	}
	// Editing a menu item: the main text is its value, whatever the display is showing (a 7-seg scrolls the name
	// first), so the tablet shows the name and the value together
	if (getCurrentUI() == &soundEditor && menuEditedItem() != nullptr) {
		menuEditedItem()->getNotificationValue(itemValue);
		if (itemValue.size() > 0) {
			mainText = itemValue.c_str();
			// The value was just looked up (an option's text) or is a number: only a copy here, so match it against
			// the latest lookups by text, which gives up when two of them differ in meaning
			mainIndex = display->have7SEG() ? deluge::l10n::recentLookupByContent(mainText) : -1;
		}
		else if (!display->have7SEG()) {
			mainText = {};
		}
	}

	std::string_view menuName;
	if (getCurrentUI() == &soundEditor) {
		MenuItem* item = menuEditedItem() != nullptr ? menuEditedItem() : soundEditor.getCurrentMenuItem();
		if (item != nullptr) {
			// Cached per item and name, as this runs on every redraw
			static MenuItem* cachedItem = nullptr;
			static char const* cachedName = nullptr;
			static int16_t cachedIndex = -1;
			menuName = item->getName();
			if (item != cachedItem || menuName.data() != cachedName) {
				cachedItem = item;
				cachedName = menuName.data();
				// The item's own string when that's the name it shows, else only if certain
				const auto own = deluge::l10n::getView(*deluge::l10n::chosenLanguage, item->name);
				cachedIndex =
				    (own.data() == menuName.data()) ? util::to_underlying(item->name) : resolveString(menuName, true);
			}
			menuName = englishFor(menuName, cachedIndex);
		}
	}

	int32_t i = 0;
	out[i++] = kStateVersion;
	out[i++] = popupText.empty() ? 0 : 1;
	i += putText(out + i, mainText);
	i += putText(out + i, englishFor(mainText, mainIndex));
	i += putText(out + i, popupText);
	i += putText(out + i, englishFor(popupText, popupIndex));
	i += putText(out + i, menuName);
	return i;
}

// Picker (any context menu): last one sent, to send only on change. Static so the big buffers stay off the stack.
void const* pickerKeyMenu = nullptr;
int32_t pickerKeyOption = -1;
char const* const* pickerKeyOptions = nullptr;
size_t pickerKeyCount = 0;
bool pickerWasOpen = false;
PLACE_SDRAM_BSS uint8_t pickerBody[4 + (kPickerNameMax + 1) * (kPickerMaxOptions + 1)];
int32_t pickerBodyLen = 0;
int32_t pendingPick = -1; ///< Option the tablet tapped, chosen from the UI timer
/// Browser action the tablet asked for, run from the UI timer: 0 none, 1 go to item pendingBrowserItem, 2 press SELECT,
/// 3 press BACK. pendingButtonDown: the button is held, so the next run lets it go.
int32_t pendingBrowser = 0;
int32_t pendingBrowserItem = -1;
bool pendingButtonDown = false;

/// Append a length byte and the English of a context menu text, up to kPickerNameMax characters
int32_t putEnglish(uint8_t* out, char const* text, int32_t max) {
	if (text == nullptr) {
		out[0] = 0;
		return 1;
	}
	const std::string_view view(text);
	const std::string_view english = englishFor(view, resolveString(view, true));
	int32_t n = 0;
	for (; n < max && n < static_cast<int32_t>(english.size()); n++) {
		const char c = english[n];
		out[1 + n] = (c >= 0x20 && c <= 0x7E) ? c : c == '\n' ? ' ' : '?';
	}
	out[0] = n;
	return n + 1;
}

/// The open context menu, or nullptr
deluge::gui::ContextMenu* openPicker() {
	UI* ui = getCurrentUI();
	if (ui == nullptr || ui->getUIType() != UIType::CONTEXT_MENU) {
		return nullptr;
	}
	return static_cast<deluge::gui::ContextMenu*>(ui);
}

/// Rebuild the PICKER body if the menu, its options or the highlighted one changed. Returns whether it changed.
/// Body: version, open (0/1), highlighted option, option count, title, then each option, all English.
bool updatePicker() {
	deluge::gui::ContextMenu* menu = openPicker();
	if (menu == nullptr) {
		if (!pickerWasOpen) {
			return false;
		}
		pickerWasOpen = false;
		pickerKeyMenu = nullptr;
		pickerBody[0] = kStateVersion;
		pickerBody[1] = 0;
		pickerBody[2] = 0;
		pickerBody[3] = 0;
		pickerBody[4] = 0;
		pickerBodyLen = 5;
		return true;
	}
	const auto options = menu->getOptions();
	const bool sameList = pickerWasOpen && menu == pickerKeyMenu && options.data() == pickerKeyOptions
	                      && options.size() == pickerKeyCount;
	if (sameList) {
		// Same list: only the highlight can have moved. Translating the list again would cost a few ms per turn.
		if (menu->currentOption == pickerKeyOption) {
			return false;
		}
		pickerKeyOption = menu->currentOption;
		pickerBody[2] = std::clamp<int32_t>(menu->currentOption, 0, 0x7F);
		return true;
	}
	pickerWasOpen = true;
	pickerKeyMenu = menu;
	pickerKeyOption = menu->currentOption;
	pickerKeyOptions = options.data();
	pickerKeyCount = options.size();

	const int32_t count = std::min<int32_t>(options.size(), kPickerMaxOptions);
	int32_t i = 0;
	pickerBody[i++] = kStateVersion;
	pickerBody[i++] = 1;
	pickerBody[i++] = std::clamp<int32_t>(menu->currentOption, 0, 0x7F);
	pickerBody[i++] = count;
	i += putEnglish(pickerBody + i, menu->getTitle(), kPickerNameMax);
	for (int32_t o = 0; o < count; o++) {
		i += putEnglish(pickerBody + i, options[o], kPickerNameMax);
	}
	pickerBodyLen = i;
	return true;
}

// Browser (preset, song, pattern and sample browsers): the window of names around the selected item
PLACE_SDRAM_BSS uint8_t browserBody[8 + (kBrowserNameMax + 1) + (kBrowserNameMax + 2) * kBrowserWindow];
int32_t browserBodyLen = 0;
bool browserWasOpen = false;
uint32_t browserKeyDir = 0;     ///< Hash of the folder path
int32_t browserKeyCount = -1;   ///< Items loaded
int32_t browserKeyDeleted = -1; ///< Items before them not loaded
int32_t browserKeyStart = -1;   ///< Absolute index of the first item sent
int32_t browserKeyCountSent = 0;
int32_t browserKeySelected = -2;

bool browserIsOpen() {
	UI* ui = getCurrentUI();
	if (ui == nullptr) {
		return false;
	}
	switch (ui->getUIType()) {
	case UIType::LOAD_INSTRUMENT_PRESET:
	case UIType::LOAD_SONG:
	case UIType::LOAD_PATTERN:
	case UIType::SAMPLE_BROWSER:
		return true;
	default:
		return false;
	}
}

uint32_t hashText(char const* text) {
	uint32_t h = 2166136261u;
	for (; text != nullptr && *text != '\0'; text++) {
		h = (h ^ static_cast<uint8_t>(*text)) * 16777619u;
	}
	return h;
}

/// What to send for the browser: 0 = nothing, 1 = the whole window (BROWSER), 2 = only the selection (BROWSER_SEL).
/// BROWSER body: version, open, base (2 bytes, absolute index of the first item), selected (2 bytes, absolute, 0x3FFF
/// if none), count, folder name, then per item a flags byte (1 = folder) and its name.
int32_t updateBrowser() {
	if (!browserIsOpen()) {
		if (!browserWasOpen) {
			return 0;
		}
		browserWasOpen = false;
		browserKeyCount = -1;
		int32_t i = 0;
		browserBody[i++] = kStateVersion;
		browserBody[i++] = 0;
		browserBody[i++] = 0;
		browserBody[i++] = 0;
		browserBody[i++] = 0x7F;
		browserBody[i++] = 0x7F;
		browserBody[i++] = 0;
		browserBody[i++] = 0;
		browserBodyLen = i;
		return 1;
	}
	const int32_t count = Browser::fileItems.getNumElements();
	const int32_t deleted = Browser::numFileItemsDeletedAtStart;
	const int32_t selectedLocal = Browser::getFileIndexSelected();
	const int32_t selected = (selectedLocal >= 0) ? deleted + selectedLocal : -1;
	const uint32_t dir = hashText(Browser::currentDir.get());

	const bool sameList =
	    browserWasOpen && dir == browserKeyDir && count == browserKeyCount && deleted == browserKeyDeleted;
	const bool inWindow =
	    selected < 0 || (selected >= browserKeyStart && selected < browserKeyStart + browserKeyCountSent);
	if (sameList && inWindow) {
		if (selected == browserKeySelected) {
			return 0;
		}
		browserKeySelected = selected;
		return 2;
	}

	browserWasOpen = true;
	browserKeyDir = dir;
	browserKeyCount = count;
	browserKeyDeleted = deleted;
	browserKeySelected = selected;
	int32_t startLocal = std::max<int32_t>(0, (selectedLocal >= 0 ? selectedLocal : 0) - kBrowserWindow / 2);
	startLocal = std::max<int32_t>(0, std::min<int32_t>(startLocal, count - kBrowserWindow));
	const int32_t sent = std::min<int32_t>(kBrowserWindow, count - startLocal);
	browserKeyStart = deleted + startLocal;
	browserKeyCountSent = sent;

	int32_t i = 0;
	browserBody[i++] = kStateVersion;
	browserBody[i++] = 1;
	browserBody[i++] = (browserKeyStart >> 7) & 0x7F;
	browserBody[i++] = browserKeyStart & 0x7F;
	const int32_t sel = selected < 0 ? 0x3FFF : std::min<int32_t>(selected, 0x3FFE);
	browserBody[i++] = (sel >> 7) & 0x7F;
	browserBody[i++] = sel & 0x7F;
	browserBody[i++] = sent;
	char const* path = Browser::currentDir.get();
	char const* folder = path;
	for (char const* c = path; c != nullptr && *c != '\0'; c++) {
		if (*c == '/') {
			folder = c + 1;
		}
	}
	i += putName(browserBody + i, folder); // Folder and file names are names, not strings: shown as they are
	for (int32_t n = 0; n < sent; n++) {
		auto* item = static_cast<FileItem*>(Browser::fileItems.getElementAddress(startLocal + n));
		browserBody[i++] = item->isFolder ? 1 : 0;
		i += putName(browserBody + i, item->displayName != nullptr ? item->displayName : item->filename.get());
	}
	browserBodyLen = i;
	return 1;
}

// ---- LOCK: Glass stays on one track (and kit row) while the hardware goes elsewhere ----
// MIRROR (no lock) is the default: Glass shows and edits what the Deluge is on. Host 03 20 01 <hi> <lo> <row> locks
// to the track at that OUTPUTS index (row = its kit row index, 127 = the kit's selected one); 03 20 00 unlocks, and a
// new subscription (03 00) does too. From then on STATE, KIT_ROWS, PARAMS, GOLD, PANEL, SOUND, KIT_SAMPLES and every
// Glass edit go to that track's clip: the one the hardware is in if it's on that track, else its active clip, else
// its first clip. The 7SEG/OLED mirror and TEXT stay the hardware's. Anything that opens a screen on the Deluge
// (shortcut pads, settings, sample markers) is refused while Glass shows another sound than the hardware edits.
// LOCK (0x5E) reports it: version, locked, OUTPUTS index (2 bytes), row (127 = none), dropped (1 = the firmware let
// go: the track or row went away, or the song changed). Sent on every subscription and when it changes.
constexpr uint8_t kLockHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x5E};
Output* lockOutput = nullptr; ///< The locked track, nullptr = MIRROR
Drum* lockDrum = nullptr;     ///< On a locked kit: the row Glass shows (nullptr = the kit's selected row)
Song* lockSong = nullptr;     ///< The song the lock was made in: a new song drops it, its outputs are gone
bool lockDropped = false;     ///< The firmware let go of the lock; reported once in LOCK
uint8_t lastLock[6];
int32_t lastLockLen = 0;

PLACE_SDRAM_TEXT void dropLock() {
	lockOutput = nullptr;
	lockDrum = nullptr;
	lockSong = nullptr;
	lockDropped = true;
}

/// Index of a track in the song's output list, or -1 if it isn't there
PLACE_SDRAM_TEXT int32_t outputIndexOf(Output* output) {
	int32_t n = 0;
	for (Output* o = currentSong != nullptr ? currentSong->firstOutput : nullptr; o != nullptr; o = o->next, n++) {
		if (o == output) {
			return n;
		}
	}
	return -1;
}

/// The locked track, checked against the song every time (deleted tracks, clip type changes and song loads)
PLACE_SDRAM_TEXT Output* lockedOutput() {
	if (lockOutput != nullptr && (currentSong == nullptr || currentSong != lockSong || outputIndexOf(lockOutput) < 0)) {
		dropLock();
	}
	return lockOutput;
}

/// The clip Glass shows and edits: the hardware's, or when locked the locked track's
PLACE_SDRAM_TEXT Clip* glassClip() {
	if (currentSong == nullptr) {
		return nullptr;
	}
	Output* locked = lockedOutput();
	if (locked == nullptr) {
		return currentSong->getCurrentClip();
	}
	Clip* current = currentSong->getCurrentClip();
	if (current != nullptr && current->output == locked) {
		return current;
	}
	Clip* clip = locked->getActiveClip();
	if (clip == nullptr) {
		clip = currentSong->getClipWithOutput(locked);
	}
	if (clip == nullptr) {
		dropLock();
		return current;
	}
	return clip;
}

/// The kit row Glass shows: the locked row on a locked kit, else the kit's selected row
PLACE_SDRAM_TEXT Drum* glassDrum(Kit* kit) {
	if (kit != nullptr && lockDrum != nullptr && lockedOutput() == kit) {
		for (Drum* d = kit->firstDrum; d != nullptr; d = d->next) {
			if (d == lockDrum) {
				return d;
			}
		}
		lockDrum = nullptr; // The row went away: show the kit's own
	}
	return kit != nullptr ? kit->selectedDrum : nullptr;
}

/// True when Glass shows what the hardware edits: no lock, or locked on the hardware's own clip and row. Actions that
/// open a screen on the Deluge (they act on the hardware's sound) only run then.
PLACE_SDRAM_TEXT bool glassIsHardware() {
	if (lockedOutput() == nullptr) {
		return true;
	}
	Clip* current = currentSong->getCurrentClip();
	if (current == nullptr || glassClip() != current) {
		return false;
	}
	if (current->output->type == OutputType::KIT) {
		auto* kit = static_cast<Kit*>(current->output);
		return glassDrum(kit) == kit->selectedDrum;
	}
	return true;
}

/// 03 20: lock on the track at OUTPUTS index `index` (and kit row `row`, 127 = the selected one), or unlock
PLACE_SDRAM_TEXT void setLock(bool on, int32_t index, int32_t row) {
	lockDropped = false;
	lockOutput = nullptr;
	lockDrum = nullptr;
	lockSong = nullptr;
	if (!on || currentSong == nullptr) {
		return;
	}
	Output* o = currentSong->firstOutput;
	for (int32_t n = 0; o != nullptr && n < index; n++) {
		o = o->next;
	}
	if (o == nullptr) {
		return;
	}
	lockOutput = o;
	lockSong = currentSong;
	if (o->type == OutputType::KIT && row != 127) {
		Drum* d = static_cast<Kit*>(o)->firstDrum;
		for (int32_t n = 0; d != nullptr && n < row; n++) {
			d = d->next;
		}
		lockDrum = d;
	}
	else if (o->type == OutputType::KIT) {
		lockDrum = static_cast<Kit*>(o)->selectedDrum;
	}
	if (glassClip() == nullptr || lockOutput == nullptr) {
		dropLock(); // A track with no clip: nothing to show
	}
}

/// The LOCK body. Returns its length.
PLACE_SDRAM_TEXT int32_t buildLock(uint8_t* out) {
	Output* locked = lockedOutput();
	const int32_t index = locked != nullptr ? outputIndexOf(locked) : 0x3FFF;
	int32_t row = 127;
	if (locked != nullptr && locked->type == OutputType::KIT) {
		Drum* drum = glassDrum(static_cast<Kit*>(locked));
		row = 0;
		for (Drum* d = static_cast<Kit*>(locked)->firstDrum; d != nullptr && d != drum; d = d->next) {
			row++;
		}
		row = std::min<int32_t>(row, 126);
	}
	int32_t i = 0;
	out[i++] = kStateVersion;
	out[i++] = locked != nullptr ? 1 : 0;
	out[i++] = (index >> 7) & 0x7F;
	out[i++] = index & 0x7F;
	out[i++] = row;
	out[i++] = lockDropped ? 1 : 0;
	return i;
}

/// The STATE body after the header and sequence byte. Returns its length.
int32_t buildState(uint8_t* out) {
	Clip* clip = glassClip();
	Output* output = (clip != nullptr) ? clip->output : nullptr;

	Sound* sound = nullptr;
	Kit* kit = nullptr;
	Drum* drum = nullptr;
	if (output != nullptr && output->type == OutputType::SYNTH) {
		sound = static_cast<SoundInstrument*>(output);
	}
	else if (output != nullptr && output->type == OutputType::KIT) {
		kit = static_cast<Kit*>(output);
		drum = glassDrum(kit);
		if (drum != nullptr && drum->type == DrumType::SOUND) {
			sound = static_cast<SoundDrum*>(drum);
		}
	}

	int32_t track = 0x3FFF;
	if (output != nullptr) {
		track = 0;
		for (Output* o = currentSong->firstOutput; o != nullptr && o != output; o = o->next) {
			track++;
		}
	}

	int32_t row = 0x7F;
	if (kit != nullptr && drum != nullptr) {
		row = 0;
		for (Drum* d = kit->firstDrum; d != nullptr && d != drum; d = d->next) {
			row++;
		}
		row = std::min<int32_t>(row, 0x7E);
	}

	int32_t i = 0;
	out[i++] = kStateVersion;
	out[i++] = (output != nullptr) ? (static_cast<uint8_t>(output->type) & 0x7F) : 0x7F;
	out[i++] = (sound != nullptr) ? (static_cast<uint8_t>(sound->getSynthMode()) & 0x7F) : 0x7F;
	out[i++] = (sound != nullptr) ? (static_cast<uint8_t>(sound->sources[0].oscType) & 0x7F) : 0x7F;
	out[i++] = (kit != nullptr) ? drumCode(drum) : engineCode(sound);
	out[i++] = engineSubCode(sound);
	out[i++] = (track >> 7) & 0x7F;
	out[i++] = track & 0x7F;
	out[i++] = row;
	i += putName(out + i, (output != nullptr) ? output->name.get() : nullptr);
	i += putName(out + i, (sound != nullptr && kit != nullptr) ? static_cast<SoundDrum*>(drum)->getName() : nullptr);
	return i;
}

/// The KIT_ROWS body: version, row count, one engine code per row. Returns 0 when not on a kit.
int32_t buildRows(uint8_t* out) {
	Clip* clip = glassClip();
	Output* output = (clip != nullptr) ? clip->output : nullptr;
	if (output == nullptr || output->type != OutputType::KIT) {
		return 0;
	}
	int32_t n = 0;
	for (Drum* d = static_cast<Kit*>(output)->firstDrum; d != nullptr && n < kStateMaxRows; d = d->next) {
		out[2 + n++] = drumCode(d);
	}
	out[0] = kStateVersion;
	out[1] = n;
	return n + 2;
}

/// Biggest body any companion message has (CLIPS is about 1350 bytes)
constexpr int32_t kMaxFramedBody = 2400;

/// Send one companion message, whole or not at all: false (nothing sent) if there isn't room in the cable's buffer
/// for all of it (a sysex cut off when the buffer fills is lost on the tablet) or the body is too big
bool sendFramed(MIDICable& cable, uint8_t const* header, bool withSeq, uint8_t const* body, int32_t bodyLen) {
	PLACE_SDRAM_BSS static uint8_t msg[7 + 1 + kMaxFramedBody + 1];
	if (bodyLen > kMaxFramedBody || static_cast<int32_t>(cable.sendBufferSpace()) < bodyLen + 24) {
		return false;
	}
	int32_t i = 0;
	memcpy(msg, header, 7);
	i += 7;
	if (withSeq) {
		msg[i++] = stateSeq;
		stateSeq = (stateSeq + 1) & 0x7F;
	}
	memcpy(msg + i, body, bodyLen);
	i += bodyLen;
	msg[i++] = 0xF7;
	cable.sendSysex(msg, i);
	return true;
}

// ---- Waveform (audio clip view, sample marker editor, sample browser preview) ----
constexpr uint8_t kWaveHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x48};
constexpr uint8_t kPlayheadHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x49};
constexpr uint8_t kDiagHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x54};
char diagLastVoice[64] = {}; ///< The last note's start, cache and stretch, kept after it ends
char lastDiag[160] = {};
constexpr int32_t kWaveSub = 12;                        ///< Tablet columns per pad column
constexpr int32_t kWaveChunks = kWaveSub;               ///< Each chunk is kDisplayWidth tablet columns
constexpr int32_t kWaveCols = kDisplayWidth * kWaveSub; ///< 192
constexpr int32_t kWaveChunksPerCall = 4;               ///< Peak work per call, to keep frames short
constexpr int32_t kWaveMaxMarkers = 6;
constexpr int32_t kWaveBodyMax = 8 + 1 + kWaveMaxMarkers * 3 + 1 + kStateNameMax + 2 * kWaveCols;
constexpr int32_t kWaveNoCol = 0x3FFF;

PLACE_SDRAM_BSS WaveformRenderData waveChunks[kWaveChunks];
Sample* waveSample = nullptr;
PLACE_SDRAM_BSS uint8_t waveBody[kWaveBodyMax];
int32_t waveBodyLen = 0;
PLACE_SDRAM_BSS uint8_t lastWave[kWaveBodyMax];
int32_t lastWaveLen = 0;
bool waveWasOpen = false;
uint32_t waveLastSendTime = 0;
int32_t lastPlayhead = -2;

/// The tablet column of a sample position, clamped to a little past either edge
int32_t waveCol(int64_t pos, int64_t xScroll, int64_t subZoom) {
	const int64_t col = (pos - xScroll) / subZoom;
	return static_cast<int32_t>(std::clamp<int64_t>(col, -1, kWaveCols + 1));
}

/// 14-bit marker column, -1 kept as 0x3FFE so the tablet can tell "off the left" from "none"
void putCol(uint8_t* out, int32_t col) {
	const int32_t v = col < 0 ? 0x3FFE : std::min<int32_t>(col, 0x3FFD);
	out[0] = (v >> 7) & 0x7F;
	out[1] = v & 0x7F;
}

/// The file name without its folders
char const* fileNameOf(Sample* sample) {
	char const* path = sample->filePath.get();
	char const* slash = strrchr(path, '/');
	return slash != nullptr ? slash + 1 : path;
}

struct WaveView {
	uint8_t kind = 0; ///< 0 none, 1 audio clip, 2 sample marker editor, 3 sample browser, 4 start offset
	Sample* sample = nullptr;
	int64_t xScroll = 0;
	int64_t xZoom = 1;
	bool reversed = false;
	bool recording = false;
	int32_t numMarkers = 0;
	uint8_t markerType[kWaveMaxMarkers];
	int64_t markerPos[kWaveMaxMarkers];
	int64_t playhead = -1; ///< Sample position, or -1
	int32_t numVoiceHeads = 0;
	int64_t voiceHeads[4];  ///< Where the voices playing this sample are, for synths and kit rows
	Sound* sound = nullptr; ///< The sound playing it (marker editor and start offset), for the diagnostics line
	int32_t source = -1;
};

/// Where the sound's voices are in this sample (the newest few), for the waveform's playheads
void addVoiceHeads(WaveView& v, Sound* sound, int32_t source) {
	if (sound == nullptr || v.sample == nullptr || source < 0 || source >= kNumSources) {
		return;
	}
	for (const auto& voice : sound->voices()) {
		if (v.numVoiceHeads >= 4) {
			break;
		}
		auto& guide = voice->guides[source];
		VoiceSample* voiceSample = voice->unisonParts[0].sources[source].voiceSample;
		if (voiceSample == nullptr || guide.audioFileHolder == nullptr
		    || guide.audioFileHolder->audioFile != v.sample) {
			continue;
		}
		v.voiceHeads[v.numVoiceHeads++] = voiceSample->getPlaySample(v.sample, &guide);
	}
}

void addMarker(WaveView& v, uint8_t type, int64_t pos) {
	if (v.numMarkers < kWaveMaxMarkers) {
		v.markerType[v.numMarkers] = type;
		v.markerPos[v.numMarkers] = pos;
		v.numMarkers++;
	}
}

/// What waveform the Deluge's pads are showing, if any. Marker types: 0 start, 1 loop start, 2 loop end, 3 end (as
/// MarkerType), 4 clip start, 5 clip end; 0x10 set on the one being edited.
WaveView currentWaveView() {
	WaveView v;
	UI* ui = getCurrentUI();
	if (ui == nullptr) {
		return v;
	}
	switch (ui->getUIType()) {
	case UIType::AUDIO_CLIP: {
		AudioClip* clip = getCurrentAudioClip();
		if (clip == nullptr) {
			return v;
		}
		v.recording = clip->getCurrentlyRecordingLinearly();
		v.sample = v.recording ? clip->recorder->sample : static_cast<Sample*>(clip->sampleHolder.audioFile);
		if (v.sample == nullptr) {
			return v;
		}
		v.kind = 1;
		const int32_t scrollTicks = currentSong->xScroll[NAVIGATION_CLIP];
		const int32_t zoomTicks = currentSong->xZoom[NAVIGATION_CLIP];
		clip->getScrollAndZoomInSamples(scrollTicks, zoomTicks, &v.xScroll, &v.xZoom);
		v.reversed = clip->sampleControls.isCurrentlyReversed();
		// Ticks to samples with the same sum the pads use: the scroll position of that tick
		int64_t pos;
		int64_t unusedZoom;
		clip->getScrollAndZoomInSamples(0, zoomTicks, &pos, &unusedZoom);
		addMarker(v, 4, pos);
		clip->getScrollAndZoomInSamples(clip->loopLength, zoomTicks, &pos, &unusedZoom);
		addMarker(v, 5, pos);
		if (playbackHandler.isEitherClockActive() && currentSong->isClipActive(clip)) {
			clip->getScrollAndZoomInSamples(static_cast<int32_t>(clip->getLivePos()), zoomTicks, &pos, &unusedZoom);
			v.playhead = pos;
		}
		return v;
	}
	case UIType::SAMPLE_MARKER_EDITOR: {
		v.sample = waveformBasicNavigator.sample;
		if (v.sample == nullptr) {
			return v;
		}
		v.kind = 2;
		v.xScroll = waveformBasicNavigator.xScroll;
		v.xZoom = waveformBasicNavigator.xZoom;
		const int32_t editing = util::to_underlying(sampleMarkerEditor.markerType);
		auto mark = [&](int32_t type, int64_t pos) { addMarker(v, type | (type == editing ? 0x10 : 0), pos); };
		AudioClip* clip = (getCurrentClip() != nullptr && getCurrentClip()->type == ClipType::AUDIO)
		                      ? getCurrentAudioClip()
		                      : nullptr;
		if (clip != nullptr) {
			mark(0, clip->sampleHolder.startPos);
			mark(3, clip->sampleHolder.endPos);
			// Audio clip playing: its playhead is in the sample's own samples here
			if (playbackHandler.isEitherClockActive() && currentSong->isClipActive(clip)
			    && clip->voiceSample != nullptr) {
				v.voiceHeads[v.numVoiceHeads++] = clip->voiceSample->getPlaySample(v.sample, &clip->guide);
			}
		}
		else if (soundEditor.currentMultiRange != nullptr) {
			auto& holder = static_cast<MultisampleRange*>(soundEditor.currentMultiRange)->sampleHolder;
			mark(0, holder.startPos);
			if (holder.loopStartPos != 0) {
				mark(1, holder.loopStartPos);
			}
			if (holder.loopEndPos != 0) {
				mark(2, holder.loopEndPos);
			}
			mark(3, holder.endPos);
			addVoiceHeads(v, soundEditor.currentSound, soundEditor.currentSourceIndex);
			v.sound = soundEditor.currentSound;
			v.source = soundEditor.currentSourceIndex;
			// A start offset moves where playback really starts: show it (yellow) whenever it isn't zero, as drum
			// engines keep a control on the same param and a row turned into a sample can carry it over
			if (soundEditor.currentSound != nullptr && soundEditor.currentParamManager != nullptr
			    && soundEditor.currentSourceIndex >= 0 && soundEditor.currentSourceIndex < kNumSources
			    && v.sample->lengthInSamples > 1) {
				const int32_t param = soundEditor.currentParamManager->getPatchedParamSet()->getValue(
				    deluge::modulation::params::LOCAL_OSC_A_START_OFFSET + soundEditor.currentSourceIndex);
				if (param != 0) {
					const int64_t length = static_cast<int64_t>(v.sample->lengthInSamples);
					const int64_t start = holder.startPos;
					const int64_t shift = (static_cast<int64_t>(param) * length) >> 30;
					const bool wraps = soundEditor.currentSound->sources[soundEditor.currentSourceIndex].offsetWraps;
					addMarker(v, 6,
					          wraps ? (((start + shift) % length) + length) % length
					                : std::clamp<int64_t>(start + shift, 0, length - 1));
				}
			}
		}
		return v;
	}
	case UIType::SOUND_EDITOR: {
		// Start offset (synth oscillators and kit rows alike): the whole sample, its start and end, and where the
		// offset makes it start (the sum Voice::applyStartOffsetToGuide does, ignoring reverse)
		MenuItem* item = soundEditor.getCurrentMenuItem();
		const int32_t source = item == &sample0StartOffsetMenu ? 0 : item == &sample1StartOffsetMenu ? 1 : -1;
		if (source < 0 || soundEditor.currentSound == nullptr || soundEditor.currentParamManager == nullptr) {
			return v;
		}
		Source& src = soundEditor.currentSound->sources[source];
		if (src.ranges.getNumElements() < 1) {
			return v;
		}
		auto* range = static_cast<MultisampleRange*>(
		    soundEditor.currentMultiRange != nullptr ? soundEditor.currentMultiRange : src.ranges.getElement(0));
		v.sample = static_cast<Sample*>(range->sampleHolder.audioFile);
		if (v.sample == nullptr || v.sample->lengthInSamples < 2) {
			return v;
		}
		v.kind = 4;
		const int64_t length = static_cast<int64_t>(v.sample->lengthInSamples);
		v.xScroll = 0;
		v.xZoom = std::max<int64_t>(kWaveSub, (length + kDisplayWidth - 1) / kDisplayWidth);
		v.reversed = src.sampleControls.isCurrentlyReversed();
		const int64_t start = range->sampleHolder.startPos;
		const int64_t end = std::min<int64_t>(range->sampleHolder.getEndPos(), length);
		addMarker(v, 0, start);
		addMarker(v, 3, end);
		const int32_t param = soundEditor.currentParamManager->getPatchedParamSet()->getValue(
		    deluge::modulation::params::LOCAL_OSC_A_START_OFFSET + source);
		const int64_t shift = (static_cast<int64_t>(param) * length) >> 30;
		int64_t offsetPos = src.offsetWraps ? (((start + shift) % length) + length) % length
		                                    : std::clamp<int64_t>(start + shift, 0, length - 1);
		addMarker(v, 6 | 0x10, offsetPos);
		addVoiceHeads(v, soundEditor.currentSound, source);
		v.sound = soundEditor.currentSound;
		v.source = source;
		return v;
	}
	case UIType::SAMPLE_BROWSER:
		if (!sampleBrowser.isShowingSamplePreview() || waveformBasicNavigator.sample == nullptr) {
			return v;
		}
		v.kind = 3;
		v.sample = waveformBasicNavigator.sample;
		v.xScroll = waveformBasicNavigator.xScroll;
		v.xZoom = waveformBasicNavigator.xZoom;
		return v;
	default:
		return v;
	}
}

/// One line on how the sample is being played, for finding why a start marker isn't heard: the holder's start, the
/// last note's own start (from its playback guide), whether it read from a pitch cache (and that cache's start) or a
/// time stretcher, the repeat mode, and what the other oscillator plays.
void buildDiag(WaveView const& v, char* out, size_t size) {
	out[0] = 0;
	if (v.sound == nullptr || v.source < 0 || v.source >= kNumSources || v.sample == nullptr) {
		return;
	}
	Sound* sound = v.sound;
	Source& src = sound->sources[v.source];
	const int32_t bytesPerSample = std::max<int32_t>(v.sample->numChannels * v.sample->byteDepth, 1);
	for (const auto& voice : sound->voices()) {
		auto& guide = voice->guides[v.source];
		VoiceSample* voiceSample = voice->unisonParts[0].sources[v.source].voiceSample;
		if (voiceSample == nullptr || guide.audioFileHolder == nullptr
		    || guide.audioFileHolder->audioFile != v.sample) {
			continue;
		}
		const int32_t guideStart =
		    (static_cast<int32_t>(guide.startPlaybackAtByte) - static_cast<int32_t>(v.sample->audioDataStartPosBytes))
		    / bytesPerSample;
		const char cacheState = voiceSample->cache == nullptr ? '-' : voiceSample->writingToCache ? 'W' : 'R';
		snprintf(diagLastVoice, sizeof(diagLastVoice), "note start %ld, cache %c%s%ld, stretch %s, preroll %ld",
		         static_cast<long>(guideStart), cacheState, voiceSample->cache != nullptr ? " from " : "",
		         static_cast<long>(voiceSample->cache != nullptr ? voiceSample->cache->skipSamplesAtStart : 0),
		         voiceSample->timeStretcher != nullptr ? "yes" : "no", static_cast<long>(guide.preRollSamples));
		break;
	}
	static constexpr char const* kRepeat[] = {"CUT", "ONCE", "LOOP", "STRETCH"};
	const int32_t repeat = std::clamp<int32_t>(util::to_underlying(src.repeatMode), 0, 3);
	Source& other = sound->sources[1 - v.source];
	char otherText[40];
	if (other.oscType == OscType::SAMPLE && other.ranges.getNumElements() > 0) {
		AudioFileHolder* holder = other.ranges.getElement(0)->getAudioFileHolder();
		const bool same = holder != nullptr && holder->audioFile == v.sample;
		snprintf(otherText, sizeof(otherText), "osc %ld sample%s", static_cast<long>(2 - v.source),
		         same ? " (same file)" : "");
	}
	else {
		snprintf(otherText, sizeof(otherText), "osc %ld type %ld", static_cast<long>(2 - v.source),
		         static_cast<long>(util::to_underlying(other.oscType)));
	}
	int64_t holderStart = -1;
	if (src.ranges.getNumElements() > 0) {
		holderStart = static_cast<SampleHolder*>(src.ranges.getElement(0)->getAudioFileHolder())->startPos;
	}
	snprintf(out, size, "start %ld | %s | %s | %ld ranges | %s", static_cast<long>(holderStart),
	         diagLastVoice[0] ? diagLastVoice : "no note yet", kRepeat[repeat],
	         static_cast<long>(src.ranges.getNumElements()), otherText);
}

/// Work out the waveform body. Returns 0 = nothing to send, 1 = send WAVEFORM. WAVEFORM body: version, open, kind,
/// flags (1 reversed, 2 recording, 4 every column known), columns (2 bytes), marker count, per marker its type and
/// column (2 bytes, 0x3FFE = left of the window), file name, then per column min and max (0 to 127, 64 = silence;
/// 127 then 0 = not known yet). Columns are kDisplayWidth * kWaveSub across the window the pads show.
int32_t updateWave(WaveView const& v) {
	int32_t i = 0;
	if (v.kind == 0) {
		waveSample = nullptr;
		if (!waveWasOpen) {
			return 0;
		}
		waveWasOpen = false;
		waveBody[i++] = kStateVersion;
		waveBody[i++] = 0;
		waveBodyLen = i;
		return 1;
	}
	waveWasOpen = true;
	const int64_t subZoom = std::max<int64_t>(1, v.xZoom / kWaveSub);
	if (v.sample != waveSample) {
		waveSample = v.sample;
		for (auto& chunk : waveChunks) {
			chunk.xScroll = -1; // Work everything out again
		}
	}

	bool complete = true;
	if (!v.recording) {
		int32_t done = 0;
		for (int32_t c = 0; c < kWaveChunks; c++) {
			WaveformRenderData& chunk = waveChunks[c];
			const int64_t chunkScroll = v.xScroll + static_cast<int64_t>(c) * kDisplayWidth * subZoom;
			const bool fresh = chunk.xScroll == chunkScroll && chunk.xZoom == subZoom;
			bool chunkComplete = fresh;
			if (fresh) {
				for (auto status : chunk.colStatus) {
					if (status == ColumnStatus::NOT_INVESTIGATED || status == ColumnStatus::PLACEHOLDER) {
						chunkComplete = false;
						break;
					}
				}
			}
			if (chunkComplete) {
				continue;
			}
			if (done >= kWaveChunksPerCall || sdRoutineLock) {
				complete = false;
				continue;
			}
			done++;
			if (!waveformRenderer.findPeaksPerCol(v.sample, chunkScroll, subZoom, &chunk, nullptr, 0, kDisplayWidth,
			                                      false)) {
				complete = false;
			}
		}
	}
	else {
		complete = false;
	}

	waveBody[i++] = kStateVersion;
	waveBody[i++] = 1;
	waveBody[i++] = v.kind;
	waveBody[i++] = (v.reversed ? 1 : 0) | (v.recording ? 2 : 0) | (complete ? 4 : 0);
	waveBody[i++] = (kWaveCols >> 7) & 0x7F;
	waveBody[i++] = kWaveCols & 0x7F;
	waveBody[i++] = v.numMarkers;
	for (int32_t m = 0; m < v.numMarkers; m++) {
		waveBody[i++] = v.markerType[m];
		putCol(waveBody + i, waveCol(v.markerPos[m], v.xScroll, subZoom));
		i += 2;
	}
	i += putName(waveBody + i, fileNameOf(v.sample));
	for (int32_t c = 0; c < kWaveChunks; c++) {
		WaveformRenderData& chunk = waveChunks[c];
		const bool usable = !v.recording && chunk.xZoom == subZoom
		                    && chunk.xScroll == v.xScroll + static_cast<int64_t>(c) * kDisplayWidth * subZoom;
		for (int32_t col = 0; col < kDisplayWidth; col++) {
			const ColumnStatus status = chunk.colStatus[col];
			if (!usable || status == ColumnStatus::NOT_INVESTIGATED) {
				waveBody[i++] = 127;
				waveBody[i++] = 0;
			}
			else if (status == ColumnStatus::BEYOND_WAVEFORM) {
				waveBody[i++] = 64;
				waveBody[i++] = 64;
			}
			else {
				waveBody[i++] = static_cast<uint8_t>(std::clamp<int32_t>((chunk.minPerCol[col] >> 25) + 64, 0, 127));
				waveBody[i++] = static_cast<uint8_t>(std::clamp<int32_t>((chunk.maxPerCol[col] >> 25) + 64, 0, 127));
			}
		}
	}
	waveBodyLen = i;
	return (complete || v.recording) ? 1 : 2; // 2 = still filling in: send now and then
}

// ---- Knobs: the main settings of the synth or kit row being played, read from its params ----
constexpr uint8_t kParamsHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x4A};
constexpr uint8_t kTransportHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x4B};
constexpr uint8_t kOutputsHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x4C};
constexpr uint8_t kClipsHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x4D};
constexpr uint8_t kArrangerHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x4E};
constexpr uint8_t kArrangerPosHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x4F};
constexpr uint8_t kClipPosHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x50};
constexpr uint8_t kBeatHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x51};
constexpr uint8_t kKitSamplesHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x52};
constexpr uint8_t kKitActiveHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x53};

/// A setting shown as a knob: the shortcut pad that opens it (what a tap presses), the group the tablet puts it in,
/// the param it reads, and its English name. Read straight from the sound's params: no menu item is asked anything
/// here, as menu items read the sound editor's state, which isn't set up (or is stale) outside the editor.
/// When a knob's pad would say CANT (worked out here from the sound, as the menu items' own checks read the editor)
enum class KnobRule : uint8_t {
	ALWAYS,
	NOT_RINGMOD,  ///< Oscillator levels
	NOT_FM,       ///< Noise
	LPF,          ///< LPF on, not FM
	HPF,          ///< HPF on, not FM
	MOD_FX_RATE,  ///< Any mod FX but BRUNO CHORUS
	MOD_FX_DEPTH, ///< Chorus, stereo chorus, grain, phaser, warble, dimension
	MOD_FX_FB,    ///< Flanger, phaser, grain, warble
	OFFSET_A,     ///< Shown only on a sample oscillator (its pad is pulse width otherwise)
	OFFSET_B,
};
struct KnobDef {
	uint8_t x;
	uint8_t y;
	uint8_t group;  ///< 0 oscillators, 1 filters, 2 envelope 1, 3 envelope 2, 4 voice, 5 effects, 6 LFOs
	bool unpatched; ///< In the unpatched param set, else the patched one
	uint16_t param;
	char const* name;
	KnobRule rule = KnobRule::ALWAYS;
};
namespace P = deluge::modulation::params;

/// A sound saved before the delay had its own feedback has its feedback following the amount (the file's single
/// delay knob). Glass shows the amount there, as the feedback menu does
int32_t unpatchedShown(UnpatchedParamSet* unpatched, PatchedParamSet* patched, int32_t param) {
	const int32_t value = unpatched->getValue(param);
	if (param == P::UNPATCHED_DELAY_FEEDBACK && value == ModControllableAudio::kDelayFeedbackFollowsAmount
	    && patched != nullptr) {
		return patched->getValue(P::GLOBAL_DELAY_FEEDBACK);
	}
	return value;
}

constexpr KnobDef kKnobs[] = {
    {2, 0, 0, false, P::LOCAL_OSC_A_VOLUME, "Osc1 level", KnobRule::NOT_RINGMOD},
    {3, 0, 0, false, P::LOCAL_OSC_B_VOLUME, "Osc2 level", KnobRule::NOT_RINGMOD},
    {2, 3, 0, false, P::LOCAL_OSC_A_START_OFFSET, "Start offset", KnobRule::OFFSET_A},
    {3, 3, 0, false, P::LOCAL_OSC_B_START_OFFSET, "Start offset", KnobRule::OFFSET_B},
    {2, 7, 0, false, P::LOCAL_NOISE_VOLUME, "Noise level", KnobRule::NOT_FM},
    {8, 7, 1, false, P::LOCAL_LPF_FREQ, "LPF frequency", KnobRule::LPF},
    {8, 6, 1, false, P::LOCAL_LPF_RESONANCE, "LPF resonance", KnobRule::LPF},
    {8, 4, 1, false, P::LOCAL_LPF_MORPH, "LPF morph", KnobRule::LPF},
    {9, 7, 1, false, P::LOCAL_HPF_FREQ, "HPF frequency", KnobRule::HPF},
    {9, 6, 1, false, P::LOCAL_HPF_RESONANCE, "HPF resonance", KnobRule::HPF},
    {9, 4, 1, false, P::LOCAL_HPF_MORPH, "HPF Morph", KnobRule::HPF},
    {8, 3, 2, false, P::LOCAL_ENV_0_ATTACK, "Env1 attack"},
    {8, 2, 2, false, P::LOCAL_ENV_0_DECAY, "Env1 decay"},
    {8, 1, 2, false, P::LOCAL_ENV_0_SUSTAIN, "Env1 sustain"},
    {8, 0, 2, false, P::LOCAL_ENV_0_RELEASE, "Env1 release"},
    {9, 3, 3, false, P::LOCAL_ENV_1_ATTACK, "Env2 attack"},
    {9, 2, 3, false, P::LOCAL_ENV_1_DECAY, "Env2 decay"},
    {9, 1, 3, false, P::LOCAL_ENV_1_SUSTAIN, "Env2 sustain"},
    {9, 0, 3, false, P::LOCAL_ENV_1_RELEASE, "Env2 release"},
    {6, 0, 4, false, P::GLOBAL_VOLUME_POST_FX, "Master level"},
    {6, 3, 4, false, P::LOCAL_PAN, "Pan"},
    {7, 0, 4, true, P::UNPATCHED_PORTAMENTO, "Portamento"},
    {12, 7, 5, false, P::GLOBAL_MOD_FX_RATE, "MOD-FX rate", KnobRule::MOD_FX_RATE},
    {12, 6, 5, false, P::GLOBAL_MOD_FX_DEPTH, "MOD-FX depth", KnobRule::MOD_FX_DEPTH},
    {12, 5, 5, true, P::UNPATCHED_MOD_FX_FEEDBACK, "MOD-FX feedback", KnobRule::MOD_FX_FB},
    {13, 3, 5, false, P::GLOBAL_REVERB_AMOUNT, "Reverb amount"},
    {14, 0, 5, false, P::GLOBAL_DELAY_RATE, "Delay rate"},
    {14, 3, 5, false, P::GLOBAL_DELAY_FEEDBACK, "Delay amount"},
    {6, 6, 5, true, P::UNPATCHED_BITCRUSHING, "Bitcrush"},
    {6, 5, 5, true, P::UNPATCHED_SAMPLE_RATE_REDUCTION, "Decimation"},
    {10, 6, 5, true, P::UNPATCHED_BASS, "Bass"},
    {11, 6, 5, true, P::UNPATCHED_TREBLE, "Treble"},
    {12, 0, 6, false, P::GLOBAL_LFO_FREQ_1, "LFO1 rate"},
    {13, 0, 6, false, P::LOCAL_LFO_LOCAL_FREQ_1, "LFO2 rate"},
};
constexpr int32_t kNumKnobs = sizeof(kKnobs) / sizeof(kKnobs[0]);
constexpr int32_t kKnobNameMax = 18;
constexpr int32_t kMaxEngineKnobs = 24;
constexpr int32_t kKnobTextMax = 10;
constexpr int32_t kParamsBodyMax = 4 + (kNumKnobs + kMaxEngineKnobs) * (8 + kKnobNameMax + kKnobTextMax);

PLACE_SDRAM_BSS uint8_t paramsBody[kParamsBodyMax];
struct EngineName {
	uint32_t param;
	char name[kKnobNameMax + 1];
};
PLACE_SDRAM_BSS EngineName engineNames[kMaxEngineKnobs]; ///< The engine controls sent in the last PARAMS, by param
int32_t numEngineNames = 0;
int32_t paramsBodyLen = 0;
PLACE_SDRAM_BSS uint8_t lastParams[kParamsBodyMax];
int32_t lastParamsLen = 0;

/// The sound being played and its params: the synth, or the kit's selected row. False if neither.
bool currentSoundAndParams(Sound*& sound, ParamManagerForTimeline*& params) {
	Clip* clip = glassClip();
	if (clip == nullptr || clip->type != ClipType::INSTRUMENT || clip->output == nullptr) {
		return false;
	}
	auto* instrumentClip = static_cast<InstrumentClip*>(clip);
	if (clip->output->type == OutputType::SYNTH) {
		sound = static_cast<SoundInstrument*>(clip->output);
		params = &clip->paramManager;
	}
	else if (clip->output->type == OutputType::KIT) {
		Drum* drum = glassDrum(static_cast<Kit*>(clip->output));
		if (drum == nullptr || drum->type != DrumType::SOUND) {
			return false;
		}
		NoteRow* row = instrumentClip->getNoteRowForDrum(drum);
		if (row == nullptr) {
			return false;
		}
		sound = static_cast<SoundDrum*>(drum);
		params = &row->paramManager;
	}
	else {
		return false;
	}
	return params->containsAnyMainParamCollections();
}

/// The 303's knobs (group 7), on their pads
struct Tb303Knob {
	uint8_t x;
	uint8_t y;
	int32_t param;
	deluge::l10n::String name;
};
constexpr Tb303Knob kTb303Knobs[] = {
    {8, 7, P::LOCAL_LPF_FREQ, deluge::l10n::String::STRING_FOR_TB303_CUTOFF},
    {8, 6, P::LOCAL_LPF_RESONANCE, deluge::l10n::String::STRING_FOR_TB303_RESONANCE},
    {4, 0, kTb303EnvModParam, deluge::l10n::String::STRING_FOR_TB303_ENV_MOD},
    {5, 0, kTb303DecayParam, deluge::l10n::String::STRING_FOR_TB303_DECAY},
    {2, 4, kTb303AccentParam, deluge::l10n::String::STRING_FOR_TB303_ACCENT},
    {2, 3, kTb303WaveformParam, deluge::l10n::String::STRING_FOR_TB303_WAVEFORM},
    {4, 5, kTb303SlideParam, deluge::l10n::String::STRING_FOR_TB303_SLIDE},
    {2, 5, kTb303DriveParam, deluge::l10n::String::STRING_FOR_TB303_DRIVE},
    {2, 6, kTb303AmpDecayParam, deluge::l10n::String::STRING_FOR_TB303_AMP_DECAY},
    // Shikaka Piranha's
    {3, 6, kTb303AccentDecayParam, deluge::l10n::String::STRING_FOR_TB303_ACCENT_DECAY},
    {2, 7, kTb303SoftAttackParam, deluge::l10n::String::STRING_FOR_TB303_SOFT_ATTACK},
    {3, 4, kTb303TrackingParam, deluge::l10n::String::STRING_FOR_TB303_TRACKING},
    {3, 3, kTb303FilterFmParam, deluge::l10n::String::STRING_FOR_TB303_FILTER_FM},
};

/// The 303's Shikaka Piranha switches (group 8), on their pads, as its menu has them
struct Tb303Switch {
	uint8_t x;
	uint8_t y;
	deluge::gui::menu_item::tb303::FishSwitch which;
	deluge::l10n::String name;
	uint8_t max;
};
constexpr Tb303Switch kTb303Switches[] = {
    {3, 7, deluge::gui::menu_item::tb303::FishSwitch::CLIPPER, deluge::l10n::String::STRING_FOR_TB303_CLIPPER, 2},
    {3, 1, deluge::gui::menu_item::tb303::FishSwitch::SWEEP, deluge::l10n::String::STRING_FOR_TB303_SWEEP, 2},
    {3, 0, deluge::gui::menu_item::tb303::FishSwitch::ACCENT_SWEEP, deluge::l10n::String::STRING_FOR_TB303_ACCENT_SWEEP,
     1},
    {3, 2, deluge::gui::menu_item::tb303::FishSwitch::HI_RESO, deluge::l10n::String::STRING_FOR_TB303_HI_RESO, 1},
    {2, 2, deluge::gui::menu_item::tb303::FishSwitch::RANGE, deluge::l10n::String::STRING_FOR_TB303_RANGE, 1},
};

/// One PARAMS entry. text: what a switch is set to (empty for a knob).
int32_t putKnob(uint8_t* out, int32_t x, int32_t y, int32_t group, int32_t flags, int32_t pos, int32_t shown,
                std::string_view name, std::string_view text) {
	int32_t i = 0;
	out[i++] = x;
	out[i++] = y;
	out[i++] = group;
	out[i++] = flags;
	out[i++] = static_cast<uint8_t>(std::clamp<int32_t>(pos, 0, 127));
	const int32_t v = std::clamp<int32_t>(shown + 8192, 0, 16383);
	out[i++] = (v >> 7) & 0x7F;
	out[i++] = v & 0x7F;
	char buffer[kKnobNameMax + 1];
	size_t n = std::min<size_t>(name.size(), kKnobNameMax);
	memcpy(buffer, name.data(), n);
	buffer[n] = 0;
	i += putName(out + i, buffer);
	char textBuffer[kKnobTextMax + 1];
	n = std::min<size_t>(text.size(), kKnobTextMax);
	memcpy(textBuffer, text.data(), n);
	textBuffer[n] = 0;
	i += putName(out + i, textBuffer);
	return i;
}

std::string_view englishOf(deluge::l10n::String string) {
	return deluge::l10n::getView(deluge::l10n::built_in::english, string);
}

/// Whether a knob's pad would open its setting (true) or say CANT. Mirrors the menu items' isRelevant(), from the
/// sound.
bool knobAvailable(KnobRule rule, Sound* sound) {
	const SynthMode mode = sound->getSynthMode();
	switch (rule) {
	case KnobRule::NOT_RINGMOD:
		return mode != SynthMode::RINGMOD;
	case KnobRule::NOT_FM:
		return mode != SynthMode::FM;
	case KnobRule::LPF:
		return mode != SynthMode::FM && sound->lpfMode != FilterMode::OFF;
	case KnobRule::HPF:
		return mode != SynthMode::FM && sound->hpfMode != FilterMode::OFF;
	case KnobRule::MOD_FX_RATE: {
		const ModFXType type = sound->getModFXType();
		return type != ModFXType::NONE && type != ModFXType::BRUNO_CHORUS;
	}
	case KnobRule::MOD_FX_DEPTH:
		return util::one_of(sound->getModFXType(),
		                    {ModFXType::CHORUS, ModFXType::CHORUS_STEREO, ModFXType::GRAIN, ModFXType::PHASER,
		                     ModFXType::WARBLE, ModFXType::DIMENSION, ModFXType::SHIFT});
	case KnobRule::MOD_FX_FB:
		return util::one_of(sound->getModFXType(), {ModFXType::FLANGER, ModFXType::PHASER, ModFXType::GRAIN,
		                                            ModFXType::WARBLE, ModFXType::SHIFT});
	case KnobRule::OFFSET_A:
	case KnobRule::OFFSET_B: {
		// As sample::isSampleModeSample()
		Source& source = sound->sources[rule == KnobRule::OFFSET_A ? 0 : 1];
		return mode == SynthMode::SUBTRACTIVE && source.oscType == OscType::SAMPLE
		       && source.hasAtLeastOneAudioFileLoaded();
	}
	default:
		return true;
	}
}

/// PARAMS body: version, open, count, then per knob its pad x and y, group, flags (1 bipolar, 2 open in the menu,
/// 4 its pad would say CANT, 8 engine control 0-127, 16 switch),
/// position (0 to 127, 64 = middle; a switch: its choice), the value the Deluge shows (2 bytes, plus 8192; a switch:
/// highest choice * 16 + lowest), its English name, and what a switch is set to.
/// The tablet sets any of them with host mode 16 (0x10) <group> <x> <y> <hi> <lo> (see applyKnob).
int32_t buildParams(uint8_t* out) {
	int32_t i = 0;
	out[i++] = kStateVersion;
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	if (!currentSoundAndParams(sound, params)) {
		out[i++] = 0;
		return i;
	}
	out[i++] = 1;
	const int32_t countAt = i++;
	int32_t count = 0;
	const bool drumEngine = sound->sources[0].oscType == OscType::DRUM_SYNTH;
	const bool editing = getCurrentUI() == &soundEditor && glassIsHardware(); // The open knob is the hardware's
	PatchedParamSet* patched = params->getPatchedParamSet();
	UnpatchedParamSet* unpatched = params->getUnpatchedParamSet();
	for (int32_t k = 0; k < kNumKnobs; k++) {
		const KnobDef& knob = kKnobs[k];
		if (knob.group == 0 && drumEngine) {
			continue; // Drum engines put their own controls on the oscillator pads
		}
		if (knob.group <= 3 && sound->synthMode == SynthMode::TB303) {
			continue; // The 303's own knobs take these pads (group 7)
		}
		const bool offset = knob.rule == KnobRule::OFFSET_A || knob.rule == KnobRule::OFFSET_B;
		const bool available = knobAvailable(knob.rule, sound);
		if (offset && !available) {
			continue; // Pulse width's pad: not a start offset here
		}
		if (knob.unpatched ? unpatched == nullptr : patched == nullptr) {
			continue;
		}
		const int32_t value =
		    knob.unpatched ? unpatchedShown(unpatched, patched, knob.param) : patched->getValue(knob.param);
		const bool pan = !knob.unpatched && knob.param == P::LOCAL_PAN;
		// Start offset shows -512 to 512, as its menu (sample::StartOffset)
		const int32_t shown = offset ? (value >> 22)
		                      : pan  ? computeCurrentValueForPan(value)
		                             : computeCurrentValueForStandardMenuItem(value);
		const bool open =
		    editing && soundEditor.currentParamShortcutX == knob.x && soundEditor.currentParamShortcutY == knob.y;
		// The names are the Deluge's own English titles for these pads. MOD-FX depth and feedback are named by the
		// Mod FX type, as on the Deluge.
		std::string_view name = knob.name;
		if (knob.rule == KnobRule::MOD_FX_DEPTH || knob.rule == KnobRule::MOD_FX_FB) {
			const deluge::l10n::Language* language = deluge::l10n::chosenLanguage;
			deluge::l10n::chosenLanguage = &deluge::l10n::built_in::english;
			name = modfx::getParamName(sound->getModFXType(),
			                           knob.rule == KnobRule::MOD_FX_DEPTH ? ModFXParam::DEPTH : ModFXParam::FEEDBACK);
			deluge::l10n::chosenLanguage = language;
		}
		i += putKnob(out + i, knob.x, knob.y, knob.group,
		             ((pan || offset) ? 1 : 0) | (open ? 2 : 0) | (available ? 0 : 4), (value >> 25) + 64, shown, name,
		             {});
		count++;
	}

	// The engine's own controls (group 7) and switches (group 8, flag 16), read from the params and the patch bytes
	auto isOpen = [&](int32_t x, int32_t y) {
		return editing && soundEditor.currentParamShortcutX == x && soundEditor.currentParamShortcutY == y;
	};
	int32_t engineCount = 0;
	numEngineNames = 0;
	if (drumEngine && patched != nullptr) {
		// Drum and synth engines: every pad of the engine's layout that holds one of its controls
		const auto engine = sound->sources[0].drumPatch().engine();
		uint32_t seen = 0;
		for (int32_t x = 0; x < kDisplayWidth && engineCount < kMaxEngineKnobs; x++) {
			for (int32_t y = 0; y < kDisplayHeight && engineCount < kMaxEngineKnobs; y++) {
				const uint32_t param = drumShortcutParam(sound, x, y);
				if (param >= deluge::modulation::params::kNumParams) {
					continue;
				}
				const int32_t slot = deluge::dsp::drum_synth::drumSlotForParam(static_cast<int32_t>(param));
				if (slot < 0 || slot >= 32 || (seen & (1u << slot))) {
					continue;
				}
				seen |= 1u << slot;
				const int32_t raw = patched->getValue(param);
				const int32_t knob = std::clamp<int32_t>(
				    (deluge::dsp::drum_synth::DrumControls::toKnob(raw) + 0x80) >> 8, 0, 127); // 0-127, as its menu
				// Its name as the Deluge gives it: the English title of the control on that pad (what the 7-seg
				// scrolls when the pad is held). Only drum control items get here, whose titles read nothing but
				// the sound being edited, so the editor is pointed at this one meanwhile.
				char title[kKnobNameMax + 1];
				std::string_view name = englishOf(deluge::dsp::drum_synth::cycKnobName(engine, slot));
				if (isDrumLayoutPad(sound, x, y)) {
					if (MenuItem* item = soundShortcutFor(sound, x, y); item != nullptr) {
						const deluge::l10n::Language* language = deluge::l10n::chosenLanguage;
						Sound* editorSound = soundEditor.currentSound;
						deluge::l10n::chosenLanguage = &deluge::l10n::built_in::english;
						soundEditor.currentSound = sound;
						const std::string_view itemTitle = item->getTitle();
						const size_t n = std::min<size_t>(itemTitle.size(), kKnobNameMax);
						memcpy(title, itemTitle.data(), n);
						title[n] = 0;
						soundEditor.currentSound = editorSound;
						deluge::l10n::chosenLanguage = language;
						if (n > 0) {
							name = std::string_view(title, n);
						}
					}
				}
				i += putKnob(out + i, x, y, 7, (isOpen(x, y) ? 2 : 0) | 8, knob, knob, name, {});
				EngineName& kept = engineNames[numEngineNames++];
				kept.param = param;
				const size_t keptLen = std::min<size_t>(name.size(), kKnobNameMax);
				memcpy(kept.name, name.data(), keptLen);
				kept.name[keptLen] = 0;
				count++;
				engineCount++;
			}
		}
		// BRUNO106's switches
		if (engine == Engine::BRUNO106) {
			using deluge::dsp::drum_synth::Patch;
			const auto& patch = sound->sources[0].drumPatch();
			const bool saw = deluge::bribe::switchRead(params, patch, Patch::BRUNO_SAW) != 0;
			const bool pulse = deluge::bribe::switchRead(params, patch, Patch::BRUNO_PULSE) != 0;
			const int32_t hpf = deluge::bribe::switchRead(params, patch, Patch::BRUNO_HPF);
			static constexpr deluge::l10n::String kHpfNames[] = {
			    deluge::l10n::String::STRING_FOR_BRUNO_HPF_FLAT, deluge::l10n::String::STRING_FOR_BRUNO_HPF_BOOST,
			    deluge::l10n::String::STRING_FOR_BRUNO_HPF_236, deluge::l10n::String::STRING_FOR_BRUNO_HPF_754};
			const bool chorus = sound->getModFXType() == ModFXType::BRUNO_CHORUS;
			const int32_t mode = std::clamp<int32_t>(sound->modfx.brunoChorusMode, 1, 3);
			static constexpr deluge::l10n::String kModeNames[] = {deluge::l10n::String::STRING_FOR_BRUNO_CHORUS_I,
			                                                      deluge::l10n::String::STRING_FOR_BRUNO_CHORUS_II,
			                                                      deluge::l10n::String::STRING_FOR_BRUNO_CHORUS_I_II};
			auto onOff = [](bool on) {
				return englishOf(on ? deluge::l10n::String::STRING_FOR_ON : deluge::l10n::String::STRING_FOR_OFF);
			};
			// A switch's shown value is its range, highest choice * 16 + lowest, for the tablet to step through
			i += putKnob(out + i, 2, 2, 8, 16 | (isOpen(2, 2) ? 2 : 0), saw, 16,
			             englishOf(deluge::l10n::String::STRING_FOR_BRUNO_SAW), onOff(saw));
			i += putKnob(out + i, 3, 2, 8, 16 | (isOpen(3, 2) ? 2 : 0), pulse, 16,
			             englishOf(deluge::l10n::String::STRING_FOR_BRUNO_PULSE), onOff(pulse));
			i += putKnob(out + i, 4, 0, 8, 16 | (isOpen(4, 0) ? 2 : 0), hpf, 3 * 16,
			             englishOf(deluge::l10n::String::STRING_FOR_BRUNO_HPF),
			             englishOf(kHpfNames[std::clamp<int32_t>(hpf, 0, 3)]));
			i += putKnob(out + i, 4, 1, 8, 16 | (isOpen(4, 1) ? 2 : 0), chorus, 16,
			             englishOf(deluge::l10n::String::STRING_FOR_BRUNO_CHORUS_ON), onOff(chorus));
			i +=
			    putKnob(out + i, 4, 2, 8, 16 | (isOpen(4, 2) ? 2 : 0) | (chorus ? 0 : 4), mode, 3 * 16 + 1,
			            englishOf(deluge::l10n::String::STRING_FOR_BRUNO_CHORUS_MODE), englishOf(kModeNames[mode - 1]));
			count += 5;
		}
	}
	else if (sound->synthMode == SynthMode::TB303 && patched != nullptr) {
		// The 303's knobs, on their pads, and its filter switch
		using S = deluge::l10n::String;
		for (const Tb303Knob& k : kTb303Knobs) {
			const int32_t raw = patched->getValue(k.param);
			i += putKnob(out + i, k.x, k.y, 7, isOpen(k.x, k.y) ? 2 : 0, (raw >> 25) + 64,
			             computeCurrentValueForStandardMenuItem(raw), englishOf(k.name), {});
			count++;
		}
		static constexpr S kFilterNames[] = {S::STRING_FOR_TB303, S::STRING_FOR_TB303_FILTER_LP18,
		                                     S::STRING_FOR_TB303_FILTER_DIRT};
		const int32_t filter = std::clamp<int32_t>(static_cast<int32_t>(sound->tb303FilterMode), 0, 2);
		i += putKnob(out + i, 5, 5, 8, 16 | (isOpen(5, 5) ? 2 : 0), filter, 2 * 16,
		             englishOf(S::STRING_FOR_TB303_FILTER), englishOf(kFilterNames[filter]));
		count++;
		for (const Tb303Switch& w : kTb303Switches) {
			namespace tb = deluge::gui::menu_item::tb303;
			const int32_t value = tb::fishSwitchValue(sound, w.which);
			// The option's name in English, as the other switches send theirs
			std::string_view text;
			switch (w.which) {
			case tb::FishSwitch::CLIPPER:
				text = englishOf(value == 0   ? S::STRING_FOR_OFF
				                 : value == 1 ? S::STRING_FOR_TB303_CLIPPER_SOFT
				                              : S::STRING_FOR_TB303_CLIPPER_HARD);
				break;
			case tb::FishSwitch::SWEEP:
				text = englishOf(value == 0   ? S::STRING_FOR_FAST
				                 : value == 1 ? S::STRING_FOR_TB303_SWEEP_NORMAL
				                              : S::STRING_FOR_SLOW);
				break;
			case tb::FishSwitch::RANGE:
				text = englishOf(value ? S::STRING_FOR_TB303_RANGE_SHIK : S::STRING_FOR_TB303);
				break;
			default:
				text = englishOf(value ? S::STRING_FOR_ON : S::STRING_FOR_OFF);
				break;
			}
			i += putKnob(out + i, w.x, w.y, 8, 16 | (isOpen(w.x, w.y) ? 2 : 0), value, w.max * 16, englishOf(w.name),
			             text);
			count++;
		}
	}
	out[countAt] = count;
	return i;
}

// ---- Gold knobs: what each of the 8 mod buttons puts on the two gold knobs ----
constexpr uint8_t kGoldHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x55};
constexpr int32_t kGoldBodyMax = 4 + 16 * (6 + kStateNameMax) + 17; // (17: a MIDI track's CC numbers)
PLACE_SDRAM_BSS uint8_t lastGold[kGoldBodyMax];
int32_t lastGoldLen = 0;

/// A gold knob's name as the Deluge's OLED popup gives it, in English. Engine controls take the name of their pad.
void goldKnobName(Sound* sound, ParamDescriptor descriptor, char* out, size_t size) {
	out[0] = 0;
	if (descriptor.isNull()) {
		strncpy(out, englishOf(deluge::l10n::String::STRING_FOR_NONE).data(), size - 1);
		out[size - 1] = 0;
		return;
	}
	const deluge::l10n::Language* language = deluge::l10n::chosenLanguage;
	deluge::l10n::chosenLanguage = &deluge::l10n::built_in::english;
	if (descriptor.isJustAParam()) {
		const int32_t p = descriptor.getJustTheParam();
		char const* name = nullptr;
		for (int32_t e = 0; e < numEngineNames; e++) {
			if (engineNames[e].param == static_cast<uint32_t>(p)) {
				name = engineNames[e].name;
				break;
			}
		}
		if (name == nullptr) {
			name = p >= P::UNPATCHED_START
			           ? deluge::modulation::params::getParamDisplayName(P::Kind::UNPATCHED_SOUND,
			                                                             p - P::UNPATCHED_START, sound)
			           : deluge::modulation::params::getParamDisplayName(P::Kind::PATCHED, p, sound);
		}
		snprintf(out, size, "%s", name != nullptr ? name : "");
	}
	else {
		// As the OLED: the source, an arrow, and the param's short name
		const PatchSource source1 = descriptor.getBottomLevelSource();
		const int32_t p = descriptor.getJustTheParam();
		char const* param = deluge::modulation::params::getPatchedParamShortName(p, sound);
		if (descriptor.hasJustOneSource()) {
			snprintf(out, size, "%s -> %s", getSourceDisplayNameForOLED(source1), param);
		}
		else {
			snprintf(out, size, "%s -> %s -> %s", sourceToStringShort(source1),
			         sourceToStringShort(descriptor.getTopLevelSource()), param);
		}
	}
	deluge::l10n::chosenLanguage = language;
}

/// The MIDI track Glass shows and its clip's params, or nullptr if it isn't one
PLACE_SDRAM_TEXT MIDIInstrument* glassMidi(ParamManagerForTimeline*& params) {
	Clip* clip = glassClip();
	if (clip == nullptr || clip->type != ClipType::INSTRUMENT || clip->output == nullptr
	    || clip->output->type != OutputType::MIDI_OUT || !clip->paramManager.containsAnyMainParamCollections()) {
		return nullptr;
	}
	params = &clip->paramManager;
	return static_cast<MIDIInstrument*>(clip->output);
}

/// GOLD for a MIDI track: the CC on each knob. Only reads: a CC that was never turned has no param yet, and stays so.
/// Returns the length after the two bytes that open it.
PLACE_SDRAM_TEXT int32_t buildMidiGold(uint8_t* out, MIDIInstrument* midi, ParamManagerForTimeline* params) {
	int32_t i = 0;
	out[i++] = midi->modKnobMode < kNumModButtons ? midi->modKnobMode : 127;
	uint8_t ccs[kNumModButtons * 2];
	int32_t n = 0;
	for (int32_t button = 0; button < kNumModButtons; button++) {
		for (int32_t w = 1; w >= 0; w--) {
			const int32_t cc = midi->modKnobCCAssignments[button * kNumPhysicalModKnobs + w];
			const bool none = cc < 0 || cc >= CC_NUMBER_NONE;
			const bool real = !none && cc < kNumRealCCNumbers;
			int32_t knobPos = 0;
			char name[kStateNameMax + 1] = {0};
			if (real) {
				MIDIParam* param = params->getMIDIParamCollection()->params.getOrCreateParamFromCC(cc, 0, false);
				knobPos =
				    param != nullptr ? MIDIParamCollection::autoparamValueToCC(param->param.getCurrentValue()) : 0;
				const std::string_view label = midi->getNameFromCC(cc);
				if (label.empty()) {
					snprintf(name, sizeof(name), "CC %d", static_cast<int>(cc));
				}
				else {
					snprintf(name, sizeof(name), "%.*s", static_cast<int>(label.size()), label.data());
				}
			}
			else if (!none) {
				// Pitch bend rests in the middle, the mod wheel and channel pressure at 0
				const int32_t dimension = cc == CC_NUMBER_PITCH_BEND   ? X_PITCH_BEND
				                          : cc == CC_NUMBER_AFTERTOUCH ? Z_PRESSURE
				                                                       : Y_SLIDE_TIMBRE;
				ExpressionParamSet* expression = params->getExpressionParamSet();
				const int32_t value = expression != nullptr ? expression->params[dimension].getCurrentValue() : 0;
				knobPos =
				    cc == CC_NUMBER_PITCH_BEND ? MIDIParamCollection::autoparamValueToCC(value) : (value >> 24) - 64;
				strncpy(name,
				        englishOf(cc == CC_NUMBER_PITCH_BEND   ? deluge::l10n::String::STRING_FOR_PITCH_BEND
				                  : cc == CC_NUMBER_AFTERTOUCH ? deluge::l10n::String::STRING_FOR_CHANNEL_PRESSURE
				                                               : deluge::l10n::String::STRING_FOR_MOD_WHEEL)
				            .data(),
				        sizeof(name) - 1);
			}
			else {
				strncpy(name, englishOf(deluge::l10n::String::STRING_FOR_NONE).data(), sizeof(name) - 1);
			}
			const int32_t pos = none ? 0 : std::clamp<int32_t>(knobPos + kKnobPosOffset, 0, 127);
			const int32_t shown =
			    8192
			    + (real ? pos
			            : view.calculateKnobPosForDisplay(P::Kind::EXPRESSION, 0,
			                                              none ? 0 : std::clamp<int32_t>(knobPos + 64, 0, 128)));
			out[i++] = none ? 4 : real ? 8 : 0;
			out[i++] = pos;
			out[i++] = (shown >> 7) & 0x7F;
			out[i++] = shown & 0x7F;
			i += putName(out + i, name);
			ccs[n++] = none ? 127 : cc;
		}
	}
	out[i++] = 1; // Its CC numbers follow
	memcpy(out + i, ccs, n);
	return i + n;
}
bool goldIsMidi = false; ///< The last GOLD was a MIDI track's: watched on the fast timer, as nothing else polls one

/// GOLD body: version, open, the mod button lit (127 if none), then for each mod button 0-7 its upper knob and its
/// lower knob: flags (1 bipolar, 2 a patch cable whose position covers -100% to +100%, 4 nothing assigned), position
/// (0 to 127), the value the Deluge shows (2 bytes, plus 8192) and the English name. On a MIDI track flag 8 is a CC (0
/// to 127, shown as it's sent), the name is its label from the track's MIDI device file or "CC 74", and after the 16
/// knobs come a 1 and their 16 CC numbers in the same order (120 pitch bend, 121 channel pressure, 122 mod wheel, 127
/// none).
int32_t buildGold(uint8_t* out) {
	int32_t i = 0;
	out[i++] = kStateVersion;
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	MIDIInstrument* midi = glassMidi(params);
	goldIsMidi = midi != nullptr;
	if (midi != nullptr) {
		out[i++] = 1;
		return i + buildMidiGold(out + i, midi, params);
	}
	if (!currentSoundAndParams(sound, params)) {
		out[i++] = 0;
		return i;
	}
	out[i++] = 1;
	uint8_t* modeAt = sound->getModKnobMode();
	out[i++] = (modeAt != nullptr && *modeAt < kNumModButtons) ? *modeAt : 127;
	PatchedParamSet* patched = params->getPatchedParamSet();
	UnpatchedParamSet* unpatched = params->getUnpatchedParamSet();
	auto* cables = static_cast<PatchCableSet*>(params->getPatchCableSetSummary()->paramCollection);
	for (int32_t button = 0; button < kNumModButtons; button++) {
		for (int32_t w = 1; w >= 0; w--) {
			const ParamDescriptor descriptor = sound->modKnobs[button][w].paramDescriptor;
			int32_t knobPos = 0;
			bool found = false;
			bool cable = false;
			P::Kind kind = P::Kind::NONE;
			int32_t paramId = 0;
			if (descriptor.isNull()) {}
			else if (descriptor.isJustAParam()) {
				const int32_t p = descriptor.getJustTheParam();
				if (p >= P::UNPATCHED_START) {
					kind = P::Kind::UNPATCHED_SOUND;
					paramId = p - P::UNPATCHED_START;
					if (unpatched != nullptr && paramId < P::kMaxNumUnpatchedParams) {
						const int32_t value = unpatched->getValue(paramId);
						knobPos =
						    value >= static_cast<int32_t>(0x80000000u - (1u << 24)) ? 64 : (value + (1 << 24)) >> 25;
						found = true;
					}
				}
				else if (patched != nullptr && p < P::kNumParams) {
					kind = P::Kind::PATCHED;
					paramId = p;
					const int32_t value = patched->getValue(p);
					if (p == P::LOCAL_OSC_A_PHASE_WIDTH || p == P::LOCAL_OSC_B_PHASE_WIDTH) {
						knobPos = (value >> 24) - 64;
					}
					else {
						knobPos =
						    value >= static_cast<int32_t>(0x80000000u - (1u << 24)) ? 64 : (value + (1 << 24)) >> 25;
					}
					found = true;
				}
			}
			else if (cables != nullptr) {
				kind = P::Kind::PATCH_CABLE;
				paramId = static_cast<int32_t>(descriptor.data);
				const uint8_t c =
				    cables->getPatchCableIndex(descriptor.getBottomLevelSource(), descriptor.getDestination());
				// As PatchCableSet::paramValueToKnobPos: -192 (amount -100%) to 64 (+100%), -64 = none
				knobPos = c == 255 ? -64 : (cables->patchCables[c].param.getCurrentValue() >> 23) - 64;
				found = true;
				cable = true;
			}
			knobPos = std::clamp<int32_t>(knobPos, cable ? -192 : -64, 64);
			// AUTOSLICE: on a sliced sample the slice knobs show the slice, the slice's start move (ms) and semitones
			int32_t slicePos;
			int32_t sliceShown;
			bool sliceBipolar;
			char sliceName[kStateNameMax + 1];
			if (view.sliceKnobForCompanion(sound, params, button, w, &slicePos, &sliceShown, &sliceBipolar, sliceName,
			                               sizeof(sliceName))) {
				out[i++] = sliceBipolar ? 1 : 0;
				out[i++] = static_cast<uint8_t>(slicePos);
				const int32_t v = std::clamp<int32_t>(sliceShown + 8192, 0, 16383);
				out[i++] = (v >> 7) & 0x7F;
				out[i++] = v & 0x7F;
				i += putName(out + i, sliceName);
				continue;
			}
			const int32_t shown = found ? view.calculateKnobPosForDisplay(kind, paramId, knobPos + 64) : 0;
			const bool bipolar = cable || (found && view.calculateKnobPosForDisplay(kind, paramId, 0) < 0);
			// A cable's position covers its whole range, -100% to +100% (flag 2), so the middle is none
			out[i++] = (bipolar ? 1 : 0) | (cable ? 2 : 0) | (descriptor.isNull() ? 4 : 0);
			out[i++] = static_cast<uint8_t>(
			    std::clamp<int32_t>(cable ? ((knobPos + 192) * 127 + 128) / 256 : knobPos + 64, 0, 127));
			const int32_t v = std::clamp<int32_t>(shown + 8192, 0, 16383);
			out[i++] = (v >> 7) & 0x7F;
			out[i++] = v & 0x7F;
			char name[kStateNameMax + 1];
			goldKnobName(sound, descriptor, name, sizeof(name));
			i += putName(out + i, name);
		}
	}
	return i;
}

// ---- BRUNO106 panel: the tablet's sliders and switches, laid out as the synth the engine comes from, both ways ----
// Each control is a 14-bit position (0 to 16383; switches send their choice). The Deluge sends PANEL when they change
// (polled with the knobs); the tablet sends 13 <id> <hi> <lo>, applied from the UI timer like a knob turn.
constexpr uint8_t kPanelHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x56};
enum PanelControl : uint8_t {
	PANEL_LFO_RATE,
	PANEL_RANGE,    ///< 0 16', 1 8', 2 4': osc 1 transpose -12, 0, +12
	PANEL_DCO_LFO,  ///< LFO 1 to pitch, up to 4 semitones
	PANEL_PWM,      ///< Pulse width; with PWM on LFO, LFO 1 sweeps it from square to there
	PANEL_PWM_MODE, ///< 0 LFO, 1 MAN
	PANEL_PULSE,
	PANEL_SAW,
	PANEL_SUB,
	PANEL_NOISE,
	PANEL_SLOP,
	PANEL_HPF, ///< 0 bass boost, 1 flat, 2 236 Hz, 3 754 Hz (the slider's order)
	PANEL_VCF_FREQ,
	PANEL_VCF_RES,
	PANEL_ENV_POL,  ///< 0 normal, 1 inverted: the sign of envelope 2 (and 3) into the cutoff
	PANEL_VCF_ENV,  ///< Envelope 2 into the cutoff, up to a cable's full 8 octaves
	PANEL_VCF_LFO,  ///< LFO 1 into the cutoff, up to 3.5 octaves
	PANEL_KYBD,     ///< Note into the cutoff, up to full tracking
	PANEL_VCA_MODE, ///< 0 ENV, 1 GATE (envelope 1 an organ gate)
	PANEL_LEVEL,
	PANEL_ENV_A, ///< Envelope 1 (the amp's)
	PANEL_ENV_D,
	PANEL_ENV_S,
	PANEL_ENV_R,
	PANEL_CHORUS, ///< 0 off, 1 I, 2 II, 3 I+II
	// The second layer
	PANEL_ENV2_A, ///< Envelope 2 (the filter's), and envelope 3 wherever it matched it (KR presets' extra sweep)
	PANEL_ENV2_D,
	PANEL_ENV2_S,
	PANEL_ENV2_R,
	PANEL_CHORUS_RATE, ///< BRUNO CHORUS rate and depth, 0 to 127 (64 = the mode's own)
	PANEL_CHORUS_DEPTH,
	PANEL_DRIVE, ///< The LPF's morph: the BRUNO106 filter's drive
	PANEL_CRUSH,
	PANEL_DECI,
	PANEL_SATURATION,
	PANEL_DELAY_AMOUNT,
	PANEL_DELAY_RATE,
	PANEL_DELAY_FEEDBACK,
	PANEL_REVERB,
	NUM_PANEL,
};
constexpr int32_t kPanelMax = 16383;
// Patched units per octave are 2^26, and a patch cable's amount is doubled into them: 2^27 per octave. Pitch cables are
// squared first (PatchCableSet::getModifiedPatchCableAmount: a^2 / 2^31 / sqrt 2), which also gives the slider its
// fine bottom end.
constexpr int32_t kDcoLfoMax = 368609688;         ///< 4 semitones: sqrt(2^27 / 3 * 2^31 * sqrt 2)
constexpr int32_t kVcfLfoMax = (1 << 27) * 7 / 2; ///< 42 semitones
constexpr int32_t kKybdMax = static_cast<int32_t>((int64_t{1} << 33) / 12); ///< Full tracking (as gen_bruno106_kr.py)
constexpr int32_t kVcfEnvMax = 1 << 30;
constexpr int32_t kPwFull = 0x7F00;              ///< The PW control's top, in DrumControls' 8.8 knob units
constexpr uint8_t kHpfToPanel[4] = {1, 0, 2, 3}; ///< Saved FLAT, BOOST, 236, 754 to the slider's order, and back
constexpr int32_t kRangeTranspose[3] = {-12, 0, 12};
constexpr int32_t kNotQuiteFull = INT32_MAX - (1 << 18); ///< One slider step below full
constexpr int32_t kNotQuiteZero = INT32_MIN + (1 << 18); ///< One slider step above none

static_assert(NUM_PANEL <= 64);
uint16_t pendingPanel[NUM_PANEL]; ///< Tablet moves not yet applied: the latest position for each bit set below
uint64_t pendingPanelMask = 0;
constexpr int32_t kMaxPanelControls = 48; ///< The most any engine's panel has
constexpr int32_t kPanelRowsMax = 16;     ///< Kit rows a drum panel lists (TRIBE, CYC, LXR, GIN)
constexpr int32_t kPanelRowNameMax = 10;  ///< Characters of each row's name sent
PLACE_SDRAM_BSS uint8_t lastPanel[3 + 2 * kMaxPanelControls + 3 + kPanelRowsMax * (2 + kPanelRowNameMax) + 12];
int32_t lastPanelLen = 0;
constexpr int32_t kPanelPollMs = 15; ///< How often an open engine panel is checked for knob turns
// What the panel shows for a setting a zero amount leaves open (the Deluge deletes a cable set to 0): kept per sound
Sound* panelFlagsSound = nullptr;
bool panelPwmLfo = false;
bool panelEnvInverted = false;
bool panelNegative[3] = {}; ///< DCO LFO, VCF LFO, KYBD cables that pointed down: kept through a pass by 0

void panelFlagsFor(Sound* sound) {
	if (sound != panelFlagsSound) {
		panelFlagsSound = sound;
		panelPwmLfo = false;
		panelEnvInverted = false;
		panelNegative[0] = panelNegative[1] = panelNegative[2] = false;
	}
}
/// Forget them: the next sound may be a new one at the same address (a preset load frees and allocates)
void panelForgetFlags() {
	panelFlagsSound = nullptr;
}

bool isBrunoSound(Sound* sound) {
	return sound->sources[0].oscType == OscType::DRUM_SYNTH
	       && deluge::dsp::drum_synth::isBruno106(sound->sources[0].drumPatch().engine());
}

int32_t panelFromStandard(int32_t value) {
	return std::clamp<int32_t>((value >> 18) + 8192, 0, kPanelMax);
}
int32_t standardFromPanel(int32_t pos) {
	return pos >= kPanelMax ? INT32_MAX : static_cast<int32_t>((static_cast<int64_t>(pos) - 8192) << 18);
}
int32_t panelFromByte(int32_t value) {
	return (std::clamp<int32_t>(value, 0, 127) * kPanelMax + 63) / 127;
}
int32_t byteFromPanel(int32_t pos) {
	return (pos * 127 + kPanelMax / 2) / kPanelMax;
}
int32_t panelFromControl(int32_t raw) {
	const int32_t knob = std::clamp<int32_t>(deluge::dsp::drum_synth::DrumControls::toKnob(raw), 0, kPwFull);
	return (knob * kPanelMax + kPwFull / 2) / kPwFull;
}
int32_t controlKnobFromPanel(int32_t pos) {
	return static_cast<int32_t>((static_cast<int64_t>(pos) * kPwFull + kPanelMax / 2) / kPanelMax);
}
/// A cable amount as a slider position, 0 at none to the top at max
int32_t panelFromAmount(int32_t amount, int32_t max) {
	const float f = std::min(1.0f, std::abs(static_cast<float>(amount)) / static_cast<float>(max));
	return static_cast<int32_t>(f * kPanelMax + 0.5f);
}
int32_t amountFromPanel(int32_t pos, int32_t max) {
	const float f = static_cast<float>(pos) / kPanelMax;
	const int32_t amount = static_cast<int32_t>(f * static_cast<float>(max) + 0.5f);
	return (pos > 0) ? std::max<int32_t>(amount, 1) : 0; // A raised slider always leaves a cable
}

int32_t envParam(int32_t envelope, int32_t stage) {
	static constexpr int32_t kFirst[4] = {P::LOCAL_ENV_0_ATTACK, P::LOCAL_ENV_0_DECAY, P::LOCAL_ENV_0_SUSTAIN,
	                                      P::LOCAL_ENV_0_RELEASE};
	return kFirst[stage] + envelope;
}
/// Envelope 1 set as an organ gate: no attack, decay or release, full sustain
bool envelope1IsGate(PatchedParamSet* patched) {
	return patched->getValue(P::LOCAL_ENV_0_ATTACK) == INT32_MIN && patched->getValue(P::LOCAL_ENV_0_DECAY) == INT32_MIN
	       && patched->getValue(P::LOCAL_ENV_0_SUSTAIN) == INT32_MAX
	       && patched->getValue(P::LOCAL_ENV_0_RELEASE) == INT32_MIN;
}

struct PanelCable {
	PatchSource source;
	int32_t param;
};

PatchCableSet* cablesOf(ParamManagerForTimeline* params) {
	ParamCollectionSummary* summary = params->getPatchCableSetSummary();
	return summary == nullptr ? nullptr : static_cast<PatchCableSet*>(summary->paramCollection);
}
int32_t cableAmount(PatchCableSet* cables, PatchSource source, int32_t param) {
	if (cables == nullptr) {
		return 0;
	}
	ParamDescriptor destination;
	destination.setToHaveParamOnly(param);
	const uint8_t c = cables->getPatchCableIndex(source, destination);
	return c == 255 ? 0 : cables->patchCables[c].param.getCurrentValue();
}

/// Every control's position, from the sound
void readPanel(Sound* sound, ParamManagerForTimeline* params, int32_t* v) {
	using deluge::dsp::drum_synth::DrumControls;
	using deluge::dsp::drum_synth::Patch;
	PatchedParamSet* patched = params->getPatchedParamSet();
	PatchCableSet* cables = cablesOf(params);
	const auto& patch = sound->sources[0].drumPatch();
	panelFlagsFor(sound);

	v[PANEL_LFO_RATE] = panelFromStandard(patched->getValue(P::GLOBAL_LFO_FREQ_1));
	const int32_t transpose = sound->sources[0].transpose;
	v[PANEL_RANGE] = transpose <= -6 ? 0 : transpose >= 6 ? 2 : 1;
	// A cable seen fixes the switch it stands for, so the switch stays put when its slider later reaches 0 (the Deluge
	// deletes a cable at 0)
	static constexpr PanelCable kSigned[3] = {{PatchSource::LFO_GLOBAL_1, P::LOCAL_PITCH_ADJUST},
	                                          {PatchSource::LFO_GLOBAL_1, P::LOCAL_LPF_FREQ},
	                                          {PatchSource::NOTE, P::LOCAL_LPF_FREQ}};
	for (int32_t k = 0; k < 3; k++) {
		const int32_t amount = cableAmount(cables, kSigned[k].source, kSigned[k].param);
		if (amount != 0) {
			panelNegative[k] = amount < 0;
		}
	}
	v[PANEL_DCO_LFO] =
	    panelFromAmount(cableAmount(cables, PatchSource::LFO_GLOBAL_1, P::LOCAL_PITCH_ADJUST), kDcoLfoMax);
	const int32_t pwmCable = cableAmount(cables, PatchSource::LFO_GLOBAL_1, P::LOCAL_MODULATOR_0_VOLUME);
	if (pwmCable != 0) {
		panelPwmLfo = true;
	}
	const bool pwmLfo = panelPwmLfo;
	// In LFO mode the knob holds half the width (the LFO swings it from square to the slider)
	const int32_t pwKnob =
	    std::clamp<int32_t>(DrumControls::toKnob(patched->getValue(P::LOCAL_MODULATOR_0_VOLUME)), 0, kPwFull);
	const int32_t pw = !pwmLfo         ? pwKnob
	                   : pwmCable != 0 ? std::clamp<int32_t>(pwmCable >> 15, 0, kPwFull)
	                                   : std::min<int32_t>(pwKnob * 2, kPwFull);
	v[PANEL_PWM] = (pw * kPanelMax + kPwFull / 2) / kPwFull;
	v[PANEL_PWM_MODE] = pwmLfo ? 0 : 1;
	v[PANEL_PULSE] = deluge::bribe::switchRead(params, patch, Patch::BRUNO_PULSE) != 0;
	v[PANEL_SAW] = deluge::bribe::switchRead(params, patch, Patch::BRUNO_SAW) != 0;
	v[PANEL_SUB] = panelFromControl(patched->getValue(P::LOCAL_MODULATOR_1_VOLUME));
	v[PANEL_NOISE] = panelFromControl(patched->getValue(P::LOCAL_MODULATOR_0_FEEDBACK));
	v[PANEL_SLOP] = panelFromControl(patched->getValue(P::LOCAL_MODULATOR_1_FEEDBACK));
	v[PANEL_HPF] = kHpfToPanel[std::min<int32_t>(deluge::bribe::switchRead(params, patch, Patch::BRUNO_HPF), 3)];
	v[PANEL_VCF_FREQ] = panelFromStandard(patched->getValue(P::LOCAL_LPF_FREQ));
	v[PANEL_VCF_RES] = panelFromStandard(patched->getValue(P::LOCAL_LPF_RESONANCE));
	const int32_t env = cableAmount(cables, PatchSource::ENVELOPE_1, P::LOCAL_LPF_FREQ);
	if (env != 0) {
		panelEnvInverted = env < 0;
	}
	v[PANEL_ENV_POL] = panelEnvInverted;
	v[PANEL_VCF_ENV] = panelFromAmount(env, kVcfEnvMax);
	v[PANEL_VCF_LFO] = panelFromAmount(cableAmount(cables, PatchSource::LFO_GLOBAL_1, P::LOCAL_LPF_FREQ), kVcfLfoMax);
	v[PANEL_KYBD] = panelFromAmount(cableAmount(cables, PatchSource::NOTE, P::LOCAL_LPF_FREQ), kKybdMax);
	const bool gate = envelope1IsGate(patched);
	v[PANEL_VCA_MODE] = gate;
	v[PANEL_LEVEL] = panelFromStandard(patched->getValue(P::GLOBAL_VOLUME_POST_FX));
	for (int32_t stage = 0; stage < 4; stage++) {
		v[PANEL_ENV_A + stage] = panelFromStandard(patched->getValue(envParam(0, stage)));
		v[PANEL_ENV2_A + stage] = panelFromStandard(patched->getValue(envParam(1, stage)));
	}
	v[PANEL_CHORUS] =
	    sound->getModFXType() == ModFXType::BRUNO_CHORUS ? std::clamp<int32_t>(sound->modfx.brunoChorusMode, 1, 3) : 0;
	v[PANEL_CHORUS_RATE] = panelFromByte(sound->modfx.brunoChorusRate);
	v[PANEL_CHORUS_DEPTH] = panelFromByte(sound->modfx.brunoChorusDepth);
	v[PANEL_DRIVE] = panelFromStandard(patched->getValue(P::LOCAL_LPF_MORPH));
	v[PANEL_DELAY_AMOUNT] = panelFromStandard(patched->getValue(P::GLOBAL_DELAY_FEEDBACK));
	v[PANEL_DELAY_RATE] = panelFromStandard(patched->getValue(P::GLOBAL_DELAY_RATE));
	v[PANEL_REVERB] = panelFromStandard(patched->getValue(P::GLOBAL_REVERB_AMOUNT));
	UnpatchedParamSet* unpatched = params->getUnpatchedParamSet();
	auto fromUnpatched = [&](int32_t param) {
		return unpatched != nullptr ? panelFromStandard(unpatchedShown(unpatched, patched, param)) : 0;
	};
	v[PANEL_CRUSH] = fromUnpatched(P::UNPATCHED_BITCRUSHING);
	v[PANEL_DECI] = fromUnpatched(P::UNPATCHED_SAMPLE_RATE_REDUCTION);
	v[PANEL_SATURATION] = fromUnpatched(P::UNPATCHED_SATURATION);
	v[PANEL_DELAY_FEEDBACK] = fromUnpatched(P::UNPATCHED_DELAY_FEEDBACK);
}

void readBrophetPanel(Sound* sound, ParamManagerForTimeline* params, int32_t* v);
bool isBrophetSound(Sound* sound);
void readWavePanel(Sound* sound, ParamManagerForTimeline* params, int32_t* v);
bool isWaveSound(Sound* sound);
uint8_t drumPanelKind(Sound* sound);
InstrumentClip* currentKitClip();
int32_t readDrumPanel(Sound* sound, ParamManagerForTimeline* params, uint8_t kind, int32_t* v);
int32_t putDrumPanelExtras(uint8_t* out, Sound* sound, uint8_t kind);
void waveSendsForget();
constexpr int32_t kNumWavePanel = 25;

/// A different panel than last time (the same sound switched engine in place, say): its remembered switches go
void notePanelKind(uint8_t kind) {
	static uint8_t lastKind = 0;
	if (kind != lastKind) {
		panelForgetFlags();
		lastKind = kind;
	}
}
constexpr int32_t kNumBrophetPanel = 43;

/// PANEL body: version, which panel (0 none, 1 BRUNO106, 2 BROPHET, 3 WAVE, 4 to 19 the table built ones), count, then
/// each control's position (2 bytes). The drum panels then add the voice (see putDrumPanelExtras) and the kit's rows of
/// that engine family.
int32_t buildPanel(uint8_t* out) {
	out[0] = kStateVersion;
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	const bool found = currentSoundAndParams(sound, params) && params->getPatchedParamSet() != nullptr;
	const uint8_t drumKind = found ? drumPanelKind(sound) : 0;
	const uint8_t kind = !found                  ? 0
	                     : isBrunoSound(sound)   ? 1
	                     : isBrophetSound(sound) ? 2
	                     : drumKind != 0         ? drumKind
	                     : isWaveSound(sound)    ? 3
	                                             : 0;
	notePanelKind(kind);
	if (kind != 3) {
		waveSendsForget(); // Showing it again sends its tables again
	}
	if (kind == 0) {
		panelForgetFlags();
		out[1] = 0;
		return 2;
	}
	int32_t v[kMaxPanelControls];
	int32_t count;
	if (kind == 1) {
		readPanel(sound, params, v);
		count = NUM_PANEL;
	}
	else if (kind == 2) {
		readBrophetPanel(sound, params, v);
		count = kNumBrophetPanel;
	}
	else if (kind == 3) {
		readWavePanel(sound, params, v);
		count = kNumWavePanel;
	}
	else {
		count = readDrumPanel(sound, params, kind, v);
	}
	out[1] = kind;
	out[2] = count;
	int32_t i = 3;
	for (int32_t c = 0; c < count; c++) {
		const int32_t pos = std::clamp<int32_t>(v[c], 0, kPanelMax);
		out[i++] = (pos >> 7) & 0x7F;
		out[i++] = pos & 0x7F;
	}
	if (kind >= 4) {
		i += putDrumPanelExtras(out + i, sound, kind);
	}
	return i;
}

/// The sound and its params as a knob turn sees them: in its clip, and on its note row for a kit row
ModelStackWithThreeMainThings* panelModelStack(void* memory, Sound* sound, ParamManagerForTimeline* params) {
	Clip* clip = glassClip();
	NoteRow* row = nullptr;
	int32_t rowIndex = 0;
	if (clip->output->type == OutputType::KIT) {
		row = static_cast<InstrumentClip*>(clip)->getNoteRowForDrum(static_cast<SoundDrum*>(sound), &rowIndex);
	}
	return setupModelStackWithThreeMainThingsIncludingNoteRow(memory, currentSong, clip, rowIndex, row, sound, params);
}

/// Before Glass moves the delay amount of a sound whose feedback follows it, the feedback takes the amount's
/// value as its own: nothing changes in what you hear, and from then on the amount moves only the amount
/// Each get...AutoParamFromId builds on the same model stack memory, so the amount's value is read before the
/// feedback is fetched: holding both at once leaves both pointing at the last one
/// A following feedback takes the amount after its cables and automation (Sound::render), so an amount with either
/// is never split: the knob's value alone would freeze the feedback where the modulation was. It keeps following.
void splitDelayFeedback(ModelStackWithThreeMainThings* modelStack) {
	PatchCableSet* cables = modelStack->paramManager->getPatchCableSetAllowJibberish();
	if (cables != nullptr) {
		ParamDescriptor amountDestination;
		amountDestination.setToHaveParamOnly(P::GLOBAL_DELAY_FEEDBACK);
		if (cables->doesDestinationDescriptorHaveAnyCables(amountDestination)) {
			return;
		}
	}
	ModelStackWithAutoParam* amount = modelStack->getPatchedAutoParamFromId(P::GLOBAL_DELAY_FEEDBACK);
	if (amount == nullptr || amount->autoParam == nullptr || amount->autoParam->isAutomated()) {
		return;
	}
	const int32_t amountValue = amount->autoParam->getCurrentValue();
	ModelStackWithAutoParam* feedback = modelStack->getUnpatchedAutoParamFromId(P::UNPATCHED_DELAY_FEEDBACK);
	if (feedback == nullptr || feedback->autoParam == nullptr
	    || feedback->autoParam->getCurrentValue() != ModControllableAudio::kDelayFeedbackFollowsAmount) {
		return;
	}
	feedback->autoParam->setCurrentValueInResponseToUserInput(amountValue, feedback);
}

void setUnpatched(ModelStackWithThreeMainThings* modelStack, int32_t param, int32_t value) {
	ModelStackWithAutoParam* withParam = modelStack->getUnpatchedAutoParamFromId(param);
	if (withParam->autoParam != nullptr && withParam->autoParam->getCurrentValue() != value) {
		withParam->autoParam->setCurrentValueInResponseToUserInput(value, withParam);
	}
}

void setPatched(ModelStackWithThreeMainThings* modelStack, int32_t param, int32_t value) {
	ModelStackWithAutoParam* withParam = modelStack->getPatchedAutoParamFromId(param);
	if (withParam->autoParam != nullptr && withParam->autoParam->getCurrentValue() != value) {
		if (param == P::GLOBAL_DELAY_FEEDBACK) {
			splitDelayFeedback(modelStack);
			withParam = modelStack->getPatchedAutoParamFromId(param); // The model stack is reused
		}
		withParam->autoParam->setCurrentValueInResponseToUserInput(value, withParam);
	}
}

/// Set a patch cable's amount as its menu does: made if needed, and deleted by the Deluge at 0
void setCable(ModelStackWithThreeMainThings* modelStack, PatchSource source, int32_t param, int32_t amount) {
	ParamCollectionSummary* summary = modelStack->paramManager->getPatchCableSetSummary();
	if (summary == nullptr || summary->paramCollection == nullptr) {
		return;
	}
	ParamDescriptor destination;
	destination.setToHaveParamOnly(param);
	ModelStackWithParamCollection* withCollection = modelStack->addParamCollectionSummary(summary);
	ModelStackWithParamId* withId = withCollection->addParamId(PatchCableSet::getParamId(destination, source));
	auto* cables = static_cast<PatchCableSet*>(summary->paramCollection);
	const bool existed = cables->getPatchCableIndex(source, destination) != 255;
	ModelStackWithAutoParam* withParam = summary->paramCollection->getAutoParamFromId(withId, amount != 0);
	if (withParam->autoParam == nullptr) {
		return;
	}
	if (!existed) {
		// As the synth's presets make them (gen_bruno106_kr.py), not the user's default polarity: envelopes
		// unipolar, LFO and note bipolar
		const uint8_t c = cables->getPatchCableIndex(source, destination);
		if (c != 255 && PatchCable::hasPolarity(source)) {
			cables->patchCables[c].polarity = (source == PatchSource::ENVELOPE_1 || source == PatchSource::ENVELOPE_2)
			                                      ? Polarity::UNIPOLAR
			                                      : Polarity::BIPOLAR;
		}
	}
	if (withParam->autoParam->getCurrentValue() != amount) {
		withParam->autoParam->setCurrentValueInResponseToUserInput(amount, withParam);
	}
}

/// One tablet move, as a knob turn or menu change on the Deluge would make it
void applyPanel(ModelStackWithThreeMainThings* modelStack, Sound* sound, ParamManagerForTimeline* params,
                int32_t control, int32_t pos) {
	using deluge::dsp::drum_synth::DrumControls;
	using deluge::dsp::drum_synth::Patch;
	PatchedParamSet* patched = params->getPatchedParamSet();
	PatchCableSet* cables = cablesOf(params);
	auto& patch = sound->sources[0].editDrumPatch();
	pos = std::clamp<int32_t>(pos, 0, kPanelMax);
	// A cable's new amount, keeping the way it points (remembered through 0, see readPanel)
	auto signed_ = [&](int32_t which, PatchSource source, int32_t param, int32_t amount) {
		const int32_t now = cableAmount(cables, source, param);
		const bool negative = now != 0 ? now < 0 : panelNegative[which];
		panelNegative[which] = negative;
		return negative ? -amount : amount;
	};

	switch (control) {
	case PANEL_LFO_RATE:
		setPatched(modelStack, P::GLOBAL_LFO_FREQ_1, standardFromPanel(pos));
		break;
	case PANEL_RANGE: {
		Source& source = sound->sources[0];
		const int32_t transpose = kRangeTranspose[std::min<int32_t>(pos, 2)];
		if (source.transpose != transpose) {
			source.transpose = transpose;
			char memory[MODEL_STACK_MAX_SIZE];
			sound->recalculateAllVoicePhaseIncrements(panelModelStack(memory, sound, params)->addSoundFlags());
		}
		break;
	}
	case PANEL_DCO_LFO:
		setCable(modelStack, PatchSource::LFO_GLOBAL_1, P::LOCAL_PITCH_ADJUST,
		         signed_(0, PatchSource::LFO_GLOBAL_1, P::LOCAL_PITCH_ADJUST, amountFromPanel(pos, kDcoLfoMax)));
		break;
	case PANEL_PWM: {
		const int32_t pw = controlKnobFromPanel(pos);
		const bool lfo =
		    cableAmount(cables, PatchSource::LFO_GLOBAL_1, P::LOCAL_MODULATOR_0_VOLUME) != 0 || panelPwmLfo;
		panelPwmLfo = lfo; // Stays LFO when the slider reaches 0 and the cable goes
		if (lfo) {
			// As KR-106's PWM on LFO: the width swings between square and the slider
			setPatched(modelStack, P::LOCAL_MODULATOR_0_VOLUME, DrumControls::fromKnob(pw / 2));
			setCable(modelStack, PatchSource::LFO_GLOBAL_1, P::LOCAL_MODULATOR_0_VOLUME, pw << 15);
		}
		else {
			setPatched(modelStack, P::LOCAL_MODULATOR_0_VOLUME, DrumControls::fromKnob(pw));
		}
		break;
	}
	case PANEL_PWM_MODE: {
		const int32_t cable = cableAmount(cables, PatchSource::LFO_GLOBAL_1, P::LOCAL_MODULATOR_0_VOLUME);
		const bool wasLfo = cable != 0 || panelPwmLfo;
		const bool toLfo = pos == 0;
		const int32_t knob =
		    std::clamp<int32_t>(DrumControls::toKnob(patched->getValue(P::LOCAL_MODULATOR_0_VOLUME)), 0, kPwFull);
		if (toLfo && !wasLfo) {
			// The knob's width becomes the top of the sweep: knob at half, LFO swinging it from square to there
			setPatched(modelStack, P::LOCAL_MODULATOR_0_VOLUME, DrumControls::fromKnob(knob / 2));
			setCable(modelStack, PatchSource::LFO_GLOBAL_1, P::LOCAL_MODULATOR_0_VOLUME, knob << 15);
		}
		else if (!toLfo && wasLfo) {
			// Back to a fixed width: the top of the sweep
			const int32_t pw =
			    cable != 0 ? std::clamp<int32_t>(cable >> 15, 0, kPwFull) : std::min<int32_t>(knob * 2, kPwFull);
			setPatched(modelStack, P::LOCAL_MODULATOR_0_VOLUME, DrumControls::fromKnob(pw));
			setCable(modelStack, PatchSource::LFO_GLOBAL_1, P::LOCAL_MODULATOR_0_VOLUME, 0);
		}
		panelPwmLfo = toLfo;
		break;
	}
	case PANEL_PULSE:
		deluge::bribe::switchWrite(modelStack, sound, Patch::BRUNO_PULSE, pos != 0);
		break;
	case PANEL_SAW:
		deluge::bribe::switchWrite(modelStack, sound, Patch::BRUNO_SAW, pos != 0);
		break;
	case PANEL_SUB:
		setPatched(modelStack, P::LOCAL_MODULATOR_1_VOLUME, DrumControls::fromKnob(controlKnobFromPanel(pos)));
		break;
	case PANEL_NOISE:
		setPatched(modelStack, P::LOCAL_MODULATOR_0_FEEDBACK, DrumControls::fromKnob(controlKnobFromPanel(pos)));
		break;
	case PANEL_SLOP:
		setPatched(modelStack, P::LOCAL_MODULATOR_1_FEEDBACK, DrumControls::fromKnob(controlKnobFromPanel(pos)));
		break;
	case PANEL_HPF:
		deluge::bribe::switchWrite(modelStack, sound, Patch::BRUNO_HPF, kHpfToPanel[std::min<int32_t>(pos, 3)]);
		break;
	case PANEL_VCF_FREQ:
		setPatched(modelStack, P::LOCAL_LPF_FREQ, standardFromPanel(pos));
		break;
	case PANEL_VCF_RES:
		setPatched(modelStack, P::LOCAL_LPF_RESONANCE, standardFromPanel(pos));
		break;
	case PANEL_ENV_POL: {
		const bool inverted = pos != 0;
		for (PatchSource source : {PatchSource::ENVELOPE_1, PatchSource::ENVELOPE_2}) {
			const int32_t amount = cableAmount(cables, source, P::LOCAL_LPF_FREQ);
			if (amount != 0 && (amount < 0) != inverted) {
				setCable(modelStack, source, P::LOCAL_LPF_FREQ, -amount);
			}
		}
		panelEnvInverted = inverted;
		break;
	}
	case PANEL_VCF_ENV: {
		const int32_t env = cableAmount(cables, PatchSource::ENVELOPE_1, P::LOCAL_LPF_FREQ);
		const bool inverted = env != 0 ? env < 0 : panelEnvInverted;
		panelEnvInverted = inverted; // Stays inverted when the slider reaches 0 and the cable goes
		const int32_t amount = amountFromPanel(pos, kVcfEnvMax);
		setCable(modelStack, PatchSource::ENVELOPE_1, P::LOCAL_LPF_FREQ, inverted ? -amount : amount);
		break;
	}
	case PANEL_VCF_LFO:
		setCable(modelStack, PatchSource::LFO_GLOBAL_1, P::LOCAL_LPF_FREQ,
		         signed_(1, PatchSource::LFO_GLOBAL_1, P::LOCAL_LPF_FREQ, amountFromPanel(pos, kVcfLfoMax)));
		break;
	case PANEL_KYBD:
		setCable(modelStack, PatchSource::NOTE, P::LOCAL_LPF_FREQ,
		         signed_(2, PatchSource::NOTE, P::LOCAL_LPF_FREQ, amountFromPanel(pos, kKybdMax)));
		break;
	case PANEL_VCA_MODE: {
		const bool gate = envelope1IsGate(patched);
		if (pos != 0 && !gate) {
			setPatched(modelStack, P::LOCAL_ENV_0_ATTACK, INT32_MIN);
			setPatched(modelStack, P::LOCAL_ENV_0_DECAY, INT32_MIN);
			setPatched(modelStack, P::LOCAL_ENV_0_SUSTAIN, INT32_MAX);
			setPatched(modelStack, P::LOCAL_ENV_0_RELEASE, INT32_MIN);
		}
		else if (pos == 0 && gate) {
			// Back to ENV: envelope 1 takes the ADSR (envelope 2's) again
			int32_t adsr[4];
			for (int32_t stage = 0; stage < 4; stage++) {
				adsr[stage] = patched->getValue(envParam(1, stage));
			}
			if (adsr[0] == INT32_MIN && adsr[1] == INT32_MIN && adsr[2] == INT32_MAX && adsr[3] == INT32_MIN) {
				adsr[2] = kNotQuiteFull; // Envelope 2 is a gate too: one step off, so ENV doesn't read back as GATE
			}
			for (int32_t stage = 0; stage < 4; stage++) {
				setPatched(modelStack, envParam(0, stage), adsr[stage]);
			}
		}
		break;
	}
	case PANEL_LEVEL:
		setPatched(modelStack, P::GLOBAL_VOLUME_POST_FX, standardFromPanel(pos));
		break;
	case PANEL_ENV_A:
	case PANEL_ENV_D:
	case PANEL_ENV_S:
	case PANEL_ENV_R: {
		// Envelope 1. GATE is envelope 1 set exactly to A0 D0 S full R0: from ENV, stop one step short of making it
		const int32_t stage = control - PANEL_ENV_A;
		int32_t value = standardFromPanel(pos);
		if (!envelope1IsGate(patched)) {
			int32_t would[4];
			for (int32_t k = 0; k < 4; k++) {
				would[k] = (k == stage) ? value : patched->getValue(envParam(0, k));
			}
			if (would[0] == INT32_MIN && would[1] == INT32_MIN && would[2] == INT32_MAX && would[3] == INT32_MIN) {
				value = (stage == 2) ? kNotQuiteFull : kNotQuiteZero;
			}
		}
		setPatched(modelStack, envParam(0, stage), value);
		break;
	}
	case PANEL_ENV2_A:
	case PANEL_ENV2_D:
	case PANEL_ENV2_S:
	case PANEL_ENV2_R: {
		// Envelope 2, and envelope 3 where it matched (the KR presets copy the ADSR there for sweeps past 8 octaves)
		const int32_t stage = control - PANEL_ENV2_A;
		const int32_t old = patched->getValue(envParam(1, stage));
		const int32_t value = standardFromPanel(pos);
		if (value == old) {
			break;
		}
		const bool linked = patched->getValue(envParam(2, stage)) == old;
		setPatched(modelStack, envParam(1, stage), value);
		if (linked) {
			setPatched(modelStack, envParam(2, stage), value);
		}
		break;
	}
	case PANEL_CHORUS_RATE:
		sound->modfx.brunoChorusRate = static_cast<uint8_t>(byteFromPanel(pos));
		break;
	case PANEL_CHORUS_DEPTH:
		sound->modfx.brunoChorusDepth = static_cast<uint8_t>(byteFromPanel(pos));
		break;
	case PANEL_DRIVE:
		setPatched(modelStack, P::LOCAL_LPF_MORPH, standardFromPanel(pos));
		break;
	case PANEL_CRUSH:
		setUnpatched(modelStack, P::UNPATCHED_BITCRUSHING, standardFromPanel(pos));
		break;
	case PANEL_DECI:
		setUnpatched(modelStack, P::UNPATCHED_SAMPLE_RATE_REDUCTION, standardFromPanel(pos));
		break;
	case PANEL_SATURATION:
		setUnpatched(modelStack, P::UNPATCHED_SATURATION, standardFromPanel(pos));
		break;
	case PANEL_DELAY_AMOUNT:
		setPatched(modelStack, P::GLOBAL_DELAY_FEEDBACK, standardFromPanel(pos));
		break;
	case PANEL_DELAY_RATE:
		setPatched(modelStack, P::GLOBAL_DELAY_RATE, standardFromPanel(pos));
		break;
	case PANEL_DELAY_FEEDBACK:
		setUnpatched(modelStack, P::UNPATCHED_DELAY_FEEDBACK, standardFromPanel(pos));
		break;
	case PANEL_REVERB:
		setPatched(modelStack, P::GLOBAL_REVERB_AMOUNT, standardFromPanel(pos));
		break;
	case PANEL_CHORUS:
		if (pos == 0) {
			if (sound->getModFXType() == ModFXType::BRUNO_CHORUS) {
				sound->setModFXType(ModFXType::NONE);
			}
		}
		else {
			if (sound->getModFXType() != ModFXType::BRUNO_CHORUS && !sound->setModFXType(ModFXType::BRUNO_CHORUS)) {
				display->displayError(Error::INSUFFICIENT_RAM);
				break;
			}
			sound->modfx.brunoChorusMode = static_cast<uint8_t>(std::min<int32_t>(pos, 3));
		}
		break;
	default:
		break;
	}
}

// ---- BROPHET panel: knobs and buttons laid out as the poly synth the engine comes from, both ways. The same
// PANEL message (panel 2) and the tablet's 03 0E <id> <hi> <lo>. Most controls are one setting each, in a table.
enum class BKind : uint8_t {
	STANDARD,  ///< A patched param on the Deluge's standard 0-50 scale
	UNPATCHED, ///< An unpatched one, the same scale
	CONTROL,   ///< An engine control (DrumControls slot), 0-127
	CABLE,     ///< A patch cable's amount, 0 to max, keeping the way it points
	BYTE,      ///< A patch byte switch, 0 or 1
	TRANSPOSE, ///< Osc A's frequency: osc 1 transpose, -24 to +24 semitones
	LFO_SHAPE, ///< LFO 1's wave type (LFOType)
	WAVE_A,    ///< brophet::WaveA
	WAVE_B,    ///< brophet::WaveB
	KEYS_B,    ///< Osc B on the keys: the patch's FIXED_B, inverted
	PM_DEST,   ///< brophet::PolyModDest
};
struct BrophetControl {
	BKind kind;
	int32_t param;                          ///< Param, control slot or patch byte
	PatchSource source = PatchSource::NONE; ///< CABLE: from
	int32_t max = 0;                        ///< CABLE: the amount at the top
	int8_t sign = -1;                       ///< CABLE: which panelNegative[] keeps its sign through 0 (-1: env's flag)
};
using DP = deluge::dsp::drum_synth::Patch;
using DC = deluge::dsp::drum_synth::DrumControls;
constexpr int32_t kLfoFreqMax = 638450709; ///< LFO 1 to pitch: 12 semitones (pitch cables are squared, see kDcoLfoMax)
constexpr int32_t kLfoFilterMax = 1 << 29; ///< LFO 1 to cutoff: 4 octaves
constexpr BrophetControl kBrophet[kNumBrophetPanel] = {
    {BKind::UNPATCHED, P::UNPATCHED_PORTAMENTO},                                      // 0 glide
    {BKind::STANDARD, P::GLOBAL_LFO_FREQ_1},                                          // 1 LFO rate
    {BKind::LFO_SHAPE, 0},                                                            // 2 LFO shape
    {BKind::CABLE, P::LOCAL_PITCH_ADJUST, PatchSource::LFO_GLOBAL_1, kLfoFreqMax, 0}, // 3 LFO to freq
    {BKind::CABLE, P::LOCAL_LPF_FREQ, PatchSource::LFO_GLOBAL_1, kLfoFilterMax, 1},   // 4 LFO to filter
    {BKind::CONTROL, DC::BROPHET_PM_ENV},                                             // 5 poly mod: filter env
    {BKind::CONTROL, DC::BROPHET_PM_OSC_B},                                           // 6 poly mod: osc B
    {BKind::PM_DEST, 0},                                                              // 7 poly mod destination
    {BKind::TRANSPOSE, 0},                                                            // 8 osc A frequency
    {BKind::WAVE_A, 0},                                                               // 9 osc A waves
    {BKind::CONTROL, DC::BROPHET_PW_A},                                               // 10 osc A pulse width
    {BKind::BYTE, DP::BROPHET_SYNC},                                                  // 11 sync
    {BKind::CONTROL, DC::BROPHET_FREQ_B},                                             // 12 osc B frequency
    {BKind::CONTROL, DC::BROPHET_FINE_B},                                             // 13 osc B fine
    {BKind::WAVE_B, 0},                                                               // 14 osc B waves
    {BKind::CONTROL, DC::BROPHET_PW_B},                                               // 15 osc B pulse width
    {BKind::BYTE, DP::BROPHET_LOW_B},                                                 // 16 osc B low freq
    {BKind::KEYS_B, 0},                                                               // 17 osc B keyboard
    {BKind::CONTROL, DC::BROPHET_MIX_A},                                              // 18 mixer osc A
    {BKind::CONTROL, DC::BROPHET_MIX_B},                                              // 19 mixer osc B
    {BKind::CONTROL, DC::BROPHET_NOISE},                                              // 20 mixer noise
    {BKind::STANDARD, P::LOCAL_LPF_FREQ},                                             // 21 cutoff
    {BKind::STANDARD, P::LOCAL_LPF_RESONANCE},                                        // 22 resonance
    {BKind::CABLE, P::LOCAL_LPF_FREQ, PatchSource::ENVELOPE_1, kVcfEnvMax, -1},       // 23 filter env amount
    {BKind::CABLE, P::LOCAL_LPF_FREQ, PatchSource::NOTE, kKybdMax, 2},                // 24 filter keyboard
    {BKind::STANDARD, P::LOCAL_LPF_MORPH},                                            // 25 filter drive
    {BKind::STANDARD, P::LOCAL_ENV_1_ATTACK},                                         // 26-29 filter envelope
    {BKind::STANDARD, P::LOCAL_ENV_1_DECAY},
    {BKind::STANDARD, P::LOCAL_ENV_1_SUSTAIN},
    {BKind::STANDARD, P::LOCAL_ENV_1_RELEASE},
    {BKind::STANDARD, P::LOCAL_ENV_0_ATTACK}, // 30-33 amp envelope
    {BKind::STANDARD, P::LOCAL_ENV_0_DECAY},
    {BKind::STANDARD, P::LOCAL_ENV_0_SUSTAIN},
    {BKind::STANDARD, P::LOCAL_ENV_0_RELEASE},
    {BKind::CONTROL, DC::BROPHET_ANALOG},                   // 34 analog
    {BKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},            // 35 volume
    {BKind::UNPATCHED, P::UNPATCHED_BITCRUSHING},           // 36 crush
    {BKind::UNPATCHED, P::UNPATCHED_SAMPLE_RATE_REDUCTION}, // 37 decimation
    {BKind::UNPATCHED, P::UNPATCHED_SATURATION},            // 38 saturation
    {BKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},            // 39 delay amount
    {BKind::STANDARD, P::GLOBAL_DELAY_RATE},                // 40 delay rate
    {BKind::UNPATCHED, P::UNPATCHED_DELAY_FEEDBACK},        // 41 delay feedback
    {BKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},             // 42 reverb
};
static_assert(kNumBrophetPanel <= kMaxPanelControls && kNumBrophetPanel <= 64);
// Osc B's waves: the three buttons as bits (saw 1, triangle 2, pulse 4) to and from brophet::WaveB
constexpr uint8_t kWaveBToBits[7] = {1, 2, 4, 3, 5, 6, 7};
constexpr uint8_t kBitsToWaveB[8] = {0, 0, 1, 3, 2, 4, 5, 6}; ///< 0 (none) can't be: kept as saw

uint16_t pendingBrophet[kNumBrophetPanel];
uint64_t pendingBrophetMask = 0;

bool isBrophetSound(Sound* sound) {
	return sound->sources[0].oscType == OscType::DRUM_SYNTH
	       && deluge::dsp::drum_synth::isBrophet(sound->sources[0].drumPatch().engine());
}

/// A cable's sign, remembered through 0 (the Deluge deletes a cable at 0)
bool cableNegative(PatchCableSet* cables, const BrophetControl& c) {
	const int32_t now = cableAmount(cables, c.source, c.param);
	bool& kept = c.sign < 0 ? panelEnvInverted : panelNegative[c.sign];
	if (now != 0) {
		kept = now < 0;
	}
	return kept;
}

void readBrophetPanel(Sound* sound, ParamManagerForTimeline* params, int32_t* v) {
	PatchedParamSet* patched = params->getPatchedParamSet();
	UnpatchedParamSet* unpatched = params->getUnpatchedParamSet();
	PatchCableSet* cables = cablesOf(params);
	const auto& patch = sound->sources[0].drumPatch();
	panelFlagsFor(sound);
	for (int32_t id = 0; id < kNumBrophetPanel; id++) {
		const BrophetControl& c = kBrophet[id];
		int32_t pos = 0;
		switch (c.kind) {
		case BKind::STANDARD:
			pos = panelFromStandard(patched->getValue(c.param));
			break;
		case BKind::UNPATCHED:
			pos = unpatched != nullptr ? panelFromStandard(unpatchedShown(unpatched, patched, c.param)) : 0;
			break;
		case BKind::CONTROL:
			pos = panelFromControl(patched->getValue(deluge::dsp::drum_synth::kDrumControlParams[c.param]));
			break;
		case BKind::CABLE:
			cableNegative(cables, c); // Keeps the sign
			pos = panelFromAmount(cableAmount(cables, c.source, c.param), c.max);
			break;
		case BKind::BYTE:
			pos = deluge::bribe::switchRead(params, patch, static_cast<DP::Param>(c.param)) != 0;
			break;
		case BKind::TRANSPOSE:
			pos = ((std::clamp<int32_t>(sound->sources[0].transpose, -24, 24) + 24) * kPanelMax + 24) / 48;
			break;
		case BKind::LFO_SHAPE:
			pos = static_cast<int32_t>(sound->lfoConfig[LFO1_ID].waveType);
			break;
		case BKind::WAVE_A:
			pos = std::min<int32_t>(deluge::bribe::switchRead(params, patch, DP::BROPHET_WAVE_A), 2);
			break;
		case BKind::WAVE_B:
			pos = kWaveBToBits[std::min<int32_t>(deluge::bribe::switchRead(params, patch, DP::BROPHET_WAVE_B), 6)];
			break;
		case BKind::KEYS_B:
			pos = patch.get(DP::BROPHET_FIXED_B) == 0;
			break;
		case BKind::PM_DEST:
			pos = std::min<int32_t>(patch.get(DP::BROPHET_PM_DEST), 2);
			break;
		}
		v[id] = pos;
	}
}

PLACE_SDRAM_TEXT void applyBrophet(ModelStackWithThreeMainThings* modelStack, Sound* sound,
                                   ParamManagerForTimeline* params, int32_t id, int32_t pos) {
	const BrophetControl& c = kBrophet[id];
	auto& patch = sound->sources[0].editDrumPatch();
	pos = std::clamp<int32_t>(pos, 0, kPanelMax);
	switch (c.kind) {
	case BKind::STANDARD:
		setPatched(modelStack, c.param, standardFromPanel(pos));
		break;
	case BKind::UNPATCHED:
		setUnpatched(modelStack, c.param, standardFromPanel(pos));
		break;
	case BKind::CONTROL:
		setPatched(modelStack, deluge::dsp::drum_synth::kDrumControlParams[c.param],
		           DC::fromKnob(controlKnobFromPanel(pos)));
		break;
	case BKind::CABLE: {
		const int32_t amount = amountFromPanel(pos, c.max);
		setCable(modelStack, c.source, c.param, cableNegative(cablesOf(params), c) ? -amount : amount);
		break;
	}
	case BKind::BYTE:
		deluge::bribe::switchWrite(modelStack, sound, static_cast<DP::Param>(c.param), pos != 0);
		break;
	case BKind::TRANSPOSE: {
		Source& source = sound->sources[0];
		const int32_t transpose = (pos * 48 + kPanelMax / 2) / kPanelMax - 24;
		if (source.transpose != transpose) {
			source.transpose = transpose;
			char memory[MODEL_STACK_MAX_SIZE];
			sound->recalculateAllVoicePhaseIncrements(panelModelStack(memory, sound, params)->addSoundFlags());
		}
		break;
	}
	case BKind::LFO_SHAPE:
		if (pos < kNumLFOTypes) {
			sound->lfoConfig[LFO1_ID].waveType = static_cast<LFOType>(pos);
			sound->resyncGlobalLFOs(); // As the LFO type menu does
		}
		break;
	case BKind::WAVE_A:
		deluge::bribe::switchWrite(modelStack, sound, DP::BROPHET_WAVE_A, std::min<int32_t>(pos, 2));
		break;
	case BKind::WAVE_B:
		deluge::bribe::switchWrite(modelStack, sound, DP::BROPHET_WAVE_B, kBitsToWaveB[pos & 7]);
		break;
	case BKind::KEYS_B:
		patch.set(DP::BROPHET_FIXED_B, pos == 0);
		break;
	case BKind::PM_DEST:
		patch.set(DP::BROPHET_PM_DEST, std::min<int32_t>(pos, 2));
		break;
	}
}

// ---- Engine panels built from a table, for the sound being played (a kit's selected row, or a synth): TRIBE (panel
// 4), CYC (5), LXR (6), GIN (7), ULTRAKIK (8), XIA (9), BRIBERING (10), 303 (11), DX7 (12), and the Deluge's own
// SUBTRACTIVE (13), FM (14) and RINGMOD (15). Each control is one setting: the engine's own, then the sound's tuning,
// level, filters and effects. The same PANEL message and the tablet's 03 14 <panel> <id> <hi> <lo>; 03 15 <row> selects
// a kit row, so the tablet's row keys pick the voice the panel edits.
enum class DKind : uint8_t {
	NONE,          ///< Not on this voice
	SLOT,          ///< An engine control (DrumControls slot), 0-127
	LXR,           ///< An LXR setting (a Patch param, kept in its control slot: lxrControlSlot)
	CHOICE,        ///< A patch byte picked from options, 0 to max, sent as the option itself
	NUMBER,        ///< A patch byte, 0-127
	TRANSPOSE,     ///< An oscillator's transpose (param: which), -48 to +48 semitones (kit rows sit a long way down)
	STANDARD,      ///< A patched param on the Deluge's standard 0-50 scale
	UNPATCHED,     ///< An unpatched param, the same scale
	MOD_TRANSPOSE, ///< An FM modulator's transpose (param: which), -48 to +48
	OSC_TYPE,      ///< An oscillator's type (param: which): sine to analog saw can be picked; wavetable, sample shown
	SYNC,          ///< Oscillator sync, 0 / 1
	LPF_MODE,   ///< As the LPF mode menu: 12 dB, 24 dB, drive, BROPHET, BRUNO106, BROOG, CHIP, BRASH101, SVF band, SVF
	            ///< notch, off
	HPF_MODE,   ///< As the HPF mode menu: SVF band, SVF notch, ladder, off
	LFO_TYPE,   ///< An LFO's wave (param: LFO1_ID or LFO2_ID)
	MODFX_TYPE, ///< ModFXType
	UNISON_NUM, ///< Unison voices, 1 to 8 (sent 0 to 7)
	UNISON_DETUNE, ///< 0 to 50
	MOD2_DEST,     ///< FM: modulator 2 into the carriers (0) or modulator 1 (1)
	TB_FILTER,     ///< 303: its filter (tb303::FilterMode)
	TB_SWITCH,     ///< 303: a Devil Fish switch (param: menu_item::tb303::FishSwitch), 0 to max
	DX_STEP,       ///< A DX7 voice byte (param: its index), 0 to max, sent as the value itself
	DX_RANGE,      ///< A DX7 voice byte, 0 to max across the control's range
	DX_OP,         ///< A DX7 operator on or off (param: its place in the voice, OP6 first)
	UK_PRESET,     ///< ULTRAKIK: load one of its presets, as its preset menu does
	XIA_VARIANT,   ///< XIA: the variant (L / B / C, G / I / H), as SYNTH MODE sets it
	RINGS_MODEL,   ///< BRIBERING: its model
	RINGS_POLY,    ///< BRIBERING: strings per voice
	// The SOUND table (every setting of the sound, below the panels): stepped ones are sent as the choice itself
	MASTER_TRANSPOSE, ///< The sound's transpose, -48 to +48 semitones (cents kept)
	POLY,             ///< PolyphonyMode (kits add CHOKE)
	PRIORITY,         ///< VoicePriority
	FILTER_ROUTE,     ///< FilterRoute
	LFO_SYNC,         ///< An LFO's sync (param: LFO id), as the sync menu's option (0 = off)
	DELAY_SYNC,       ///< The delay's sync, the same way
	DELAY_PINGPONG,   ///< 0 / 1
	DELAY_ANALOG,     ///< 0 digital, 1 analog
	CRUSH_TYPE,       ///< dsp::CrushType
	SAT_TYPE,         ///< dsp::SaturationType
	CLIP_TYPE,        ///< The song's master clip type (dsp::MasterClipType)
	CLIP_DRIVE,       ///< The song's master clip drive, 0 to 24 dB
	CLIP_CEIL,        ///< The song's master clip ceiling, -12 to 0 dB, sent plus 12
	SIDECHAIN_SEND,   ///< Send to sidechain, 0 to 50
	REVERB,           ///< The song's reverb (param: 0 room size, 1 damping, 2 width, 3 HPF, 4 LPF), 0 to 50
	UNISON_SPREAD,    ///< Unison stereo spread, 0 to 50
	PAN_SPREAD,       ///< Voice pan spread, 0 to 50
	// BROOG
	CABLE,    ///< A patch cable's amount (to param, from source), 0 to amount, its sign kept
	KBD,      ///< KEYBOARD CONTROL: the note to the cutoff, off / 1 / 2 / both, as the instrument's two switches
	DECAY_SW, ///< The DECAY switch (patch byte BROOG_DECAY_SW): on, both envelopes release at their decay's time
	ROCKERS, ///< The mixer's rockers as volumes (bits: off, 1 osc 1, 2 osc 2, 4 osc 3, 8 noise): off sets the volume to
	         ///< 0, so the Deluge turns it back on with the volume. Shown off at volume 0 or a song's old rocker bit.
	ENV_DECAY, ///< An envelope's decay (param: 0 or 1), and with the DECAY switch on its release too
	// Massive reverbs and stutter modes
	REVERB_MODEL,      ///< The song's reverb model (dsp::Reverb::Model)
	REVERB_EXTRA,      ///< A VOID control (param: 0 feedback, 1 warp, 2 density, 3 mod rate, 4 mod depth), 0 to 50
	STUTTER_MODE,      ///< The stutter this sound plays (its own, or the song's when it follows the song): StutterMode
	STUTTER_VARIATION, ///< That stutter's variation, A to D
	// BRIBERSAW
	BS_SETTING,        ///< A BRIBERSAW osc's own setting (param: osc * 4 + 0 DENSITY, 1 WIDTH, 2 SUB, 3 SUB SHAPE)
	BS_HALF,           ///< An osc's PULSE WIDTH (SHAPE) on its own 0 to 50 scale (param: the patched param)
	BS_OSC2,           ///< Osc 2 a BRIBERSAW (1) or a plain square (0)
	STUTTER_MIX,       ///< That stutter's micro-loop mix, 0 to 50
	STUTTER_QUANTIZE,  ///< That stutter's quantize, 0 / 1
	STUTTER_DIRECTION, ///< The sound's stutter direction, as STUTTER > DIRECTION: 0 use song, 1 forward, 2 reversed,
	                   ///< 3 ping pong, 4 reversed ping pong
	COMP_MODE,         ///< The compressor's mode (dsp::CompMode)
	COMP_VALUE, ///< A compressor setting (param: 0 ratio, 1 attack, 2 release, 3 blend, 4 HPF), as its menu's 0 to 128
	// CHIP
	CHIP_SETTING, ///< A CHIP osc's own setting (param: osc * 4 + 0 MODEL, 1 MACRO, 2 SPEED, 3 VOL STEPS), as its option
	CHIP_OSC2,    ///< Osc 2 a CHIP (1) or a plain square (0)
	// BRASH101
	DELAY_TIME, ///< The delay's rate (GLOBAL_DELAY_RATE) turned over: up is a longer time, 0 to 50
};
struct DrumPanelControl {
	DKind kind;
	int32_t param = 0;                      ///< Slot, Patch param, patched param, oscillator or voice byte
	uint8_t max = 0;                        ///< The last option, or the top of a DX7 range
	PatchSource source = PatchSource::NONE; ///< CABLE: from
	int32_t amount = 0;                     ///< CABLE: the amount at the top
};
constexpr int32_t kNumTribePanel = 21;
constexpr int32_t kNumCycPanel = 14;
constexpr int32_t kNumLxrPanel = 22;
constexpr int32_t kNumGinPanel = 22;
constexpr int32_t kNumUltrakikPanel = 26;
constexpr int32_t kNumXiaPanel = 17;
constexpr int32_t kNumRingsPanel = 16;
constexpr int32_t kNumTb303Panel = 25;
constexpr int32_t kNumDx7Panel = 33;
constexpr int32_t kNumSubtractivePanel = 40;
constexpr int32_t kNumFmPanel = 32;
constexpr int32_t kNumRingmodPanel = 33;
constexpr int32_t kNumBroogPanel = 40;
constexpr int32_t kNumBribersawPanel = 39;
constexpr int32_t kNumChipPanel = 39;
constexpr int32_t kNumBrash101Panel = 37;
constexpr int32_t kMaxDrumPanel = 40;
/// The last table built panel kind (BRASH101). Glass moves and touches for kinds past it are dropped: raise it with
/// every new panel kind
constexpr uint8_t kLastTablePanel = 19;
constexpr int32_t kDrumTranspose = 48;
/// The panels' osc Type knobs read up to SAMPLE (the page's list ends there: an input on osc 2 shows as SAMPLE). Named,
/// not a number, so a type put in before SAMPLE (CHIP was) can't clamp SAMPLE onto it
constexpr uint8_t kLastPanelOscType = util::to_underlying(OscType::SAMPLE);
using PC = DrumPanelControl;
// The row's own settings, at the end of most drum panels
#define DRUM_PANEL_ROW                                                                                                 \
	{DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX}, {DKind::STANDARD, P::LOCAL_PAN},                                      \
	    {DKind::STANDARD, P::LOCAL_LPF_FREQ}, {DKind::STANDARD, P::LOCAL_HPF_FREQ},                                    \
	    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK}, {                                                                 \
		DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT                                                                       \
	}
constexpr DrumPanelControl kTribePanel[kNumTribePanel] = {
    {DKind::SLOT, DC::TR_MORPH},
    {DKind::SLOT, DC::TR_TONE},
    {DKind::SLOT, DC::TR_SWEEP},
    {DKind::SLOT, DC::TR_SWEEP_TIME},
    {DKind::SLOT, DC::TR_ATTACK},
    {DKind::SLOT, DC::TR_NOISE},
    {DKind::SLOT, DC::TR_NOISE_TONE},
    {DKind::SLOT, DC::TR_NOISE_DECAY},
    {DKind::SLOT, DC::TR_SPREAD},
    {DKind::SLOT, DC::TR_CHARACTER},
    {DKind::SLOT, DC::TR_DRIVE},
    {DKind::SLOT, DC::TR_DECAY},
    {DKind::CHOICE, DP::XIA_PUNCH, 1},
    {DKind::NUMBER, DP::TR_CRUSH},
    {DKind::TRANSPOSE},
    DRUM_PANEL_ROW,
};
constexpr DrumPanelControl kCycPanel[kNumCycPanel] = {
    {DKind::SLOT, DC::CYC_MACRO1},
    {DKind::SLOT, DC::CYC_MACRO2},
    {DKind::SLOT, DC::CYC_MACRO3},
    {DKind::SLOT, DC::CYC_MACRO4},
    {DKind::SLOT, DC::COMMON_DECAY},
    {DKind::SLOT, DC::CYC_DRIVE},
    {DKind::CHOICE, DP::XIA_PUNCH, 1},
    {DKind::TRANSPOSE},
    DRUM_PANEL_ROW,
};
// LXR: the voice's standard layout slots (the firmware's drumLayouts, by engine), then the row
constexpr DrumPanelControl kLxrDrumPanel[16] = {
    {DKind::SLOT, DC::COMMON_DECAY},
    {DKind::SLOT, DC::LXR_DRIVE},
    {DKind::TRANSPOSE},
    {DKind::LXR, DP::PITCH_AMOUNT},
    {DKind::LXR, DP::PITCH_DECAY},
    {DKind::LXR, DP::FM_AMOUNT},
    {DKind::LXR, DP::MOD_COARSE},
    {DKind::LXR, DP::PITCH_SLOPE},
    {DKind::CHOICE, DP::OSC_WAVE, 4},
    {DKind::CHOICE, DP::MIX_MODE, 1},
    {DKind::CHOICE, DP::MOD_WAVE, 4},
    {DKind::LXR, DP::MOD_FINE},
    {DKind::CHOICE, DP::TRANS_MODE, 13},
    {DKind::LXR, DP::TRANS_VOLUME},
    {DKind::LXR, DP::TRANS_PITCH},
    {DKind::NONE},
};
constexpr DrumPanelControl kLxrSnarePanel[16] = {
    {DKind::SLOT, DC::COMMON_DECAY},
    {DKind::SLOT, DC::LXR_DRIVE},
    {DKind::TRANSPOSE},
    {DKind::LXR, DP::PITCH_AMOUNT},
    {DKind::LXR, DP::PITCH_DECAY},
    {DKind::LXR, DP::NOISE_MIX},
    {DKind::LXR, DP::NOISE_CUTOFF},
    {DKind::LXR, DP::PITCH_SLOPE},
    {DKind::CHOICE, DP::OSC_WAVE, 4},
    {DKind::LXR, DP::NOISE_PITCH},
    {DKind::CHOICE, DP::NOISE_FILTER_TYPE, 3},
    {DKind::LXR, DP::NOISE_RESONANCE},
    {DKind::CHOICE, DP::TRANS_MODE, 13},
    {DKind::LXR, DP::TRANS_VOLUME},
    {DKind::LXR, DP::TRANS_PITCH},
    {DKind::NONE},
};
constexpr DrumPanelControl kLxrMetalPanel[16] = {
    {DKind::SLOT, DC::COMMON_DECAY},
    {DKind::SLOT, DC::LXR_DRIVE},
    {DKind::TRANSPOSE},
    {DKind::NONE},
    {DKind::NONE},
    {DKind::LXR, DP::FM_AMOUNT},
    {DKind::LXR, DP::FM2_AMOUNT},
    {DKind::LXR, DP::MOD2_COARSE},
    {DKind::CHOICE, DP::OSC_WAVE, 4},
    {DKind::CHOICE, DP::MOD_WAVE, 4},
    {DKind::LXR, DP::MOD_COARSE},
    {DKind::LXR, DP::MOD_FINE},
    {DKind::CHOICE, DP::TRANS_MODE, 13},
    {DKind::LXR, DP::TRANS_VOLUME},
    {DKind::LXR, DP::TRANS_PITCH},
    {DKind::CHOICE, DP::MOD2_WAVE, 4},
};
constexpr DrumPanelControl kDrumRow[6] = {DRUM_PANEL_ROW};
constexpr DrumPanelControl kGinPanel[kNumGinPanel] = {
    {DKind::CHOICE, DP::GIN_WAVE, 2},
    {DKind::SLOT, DC::GIN_TONE_ATTACK},
    {DKind::SLOT, DC::GIN_TONE_DECAY},
    {DKind::CHOICE, DP::GIN_MOD_MODE, 2},
    {DKind::SLOT, DC::GIN_MOD_RATE},
    {DKind::SLOT, DC::GIN_MOD_AMOUNT},
    {DKind::SLOT, DC::GIN_MIX},
    {DKind::CHOICE, DP::NOISE_FILTER_TYPE, 3},
    {DKind::SLOT, DC::GIN_NOISE_FREQ},
    {DKind::SLOT, DC::GIN_NOISE_RES},
    {DKind::CHOICE, DP::GIN_NOISE_ENV, 2},
    {DKind::SLOT, DC::GIN_NOISE_ATTACK},
    {DKind::SLOT, DC::GIN_NOISE_DECAY},
    {DKind::SLOT, DC::GIN_DRIVE},
    {DKind::SLOT, DC::COMMON_DECAY},
    {DKind::TRANSPOSE},
    {DKind::SLOT, DC::GIN_EQ_FREQ},
    {DKind::NUMBER, DP::GIN_EQ_GAIN},
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},
    {DKind::STANDARD, P::LOCAL_PAN},
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},
};
// ULTRAKIK: pitch, body, click, drive, amp, its presets, then the row
constexpr DrumPanelControl kUltrakikPanel[kNumUltrakikPanel] = {
    {DKind::SLOT, DC::UK_PUNCH},
    {DKind::SLOT, DC::UK_SWEEP},
    {DKind::SLOT, DC::UK_SWEEP_TIME},
    {DKind::SLOT, DC::UK_BEND},
    {DKind::NUMBER, DP::UK_BEND_TIME},
    {DKind::CHOICE, DP::UK_WAVE, 3},
    {DKind::SLOT, DC::UK_FOLD},
    {DKind::SLOT, DC::UK_GRIT},
    {DKind::SLOT, DC::UK_SUB},
    {DKind::SLOT, DC::UK_HOLD},
    {DKind::SLOT, DC::UK_CLICK},
    {DKind::CHOICE, DP::UK_CLICK_TYPE, 3},
    {DKind::SLOT, DC::UK_CLICK_TONE},
    {DKind::NUMBER, DP::UK_SNAP},
    {DKind::SLOT, DC::UK_DRIVE},
    {DKind::CHOICE, DP::UK_DRIVE_TYPE, 3},
    {DKind::NUMBER, DP::UK_CRUSH},
    {DKind::SLOT, DC::UK_DECAY},
    {DKind::TRANSPOSE},
    {DKind::UK_PRESET, 0, 15},
    DRUM_PANEL_ROW,
};
// XIA: DXIA's three operators or DIIA's partials, the engine, the variant, the tuning, then the row
constexpr DrumPanelControl kXiaTiaPanel[11] = {
    {DKind::SLOT, DC::ENGINE_DECAY}, {DKind::SLOT, DC::DRIVE},     {DKind::TRANSPOSE},
    {DKind::SLOT, DC::TIA_BLENDEX1}, {DKind::SLOT, DC::TIA_FREQ1}, {DKind::CHOICE, DP::XIA_PUNCH, 1},
    {DKind::SLOT, DC::TIA_BLENDEX2}, {DKind::SLOT, DC::TIA_FREQ2}, {DKind::SLOT, DC::TIA_BLENDEX3},
    {DKind::SLOT, DC::TIA_FREQ3},    {DKind::XIA_VARIANT, 0, 2},
};
constexpr DrumPanelControl kXiaIiaPanel[11] = {
    {DKind::SLOT, DC::ENGINE_DECAY},
    {DKind::SLOT, DC::DRIVE},
    {DKind::TRANSPOSE},
    {DKind::SLOT, DC::IIA_WEIGHT},
    {DKind::SLOT, DC::IIA_ALLOY},
    {DKind::CHOICE, DP::XIA_PUNCH, 1},
    {DKind::SLOT, DC::IIA_SHAPE},
    {DKind::SLOT, DC::IIA_STRIKE},
    {DKind::NONE},
    {DKind::NONE},
    {DKind::XIA_VARIANT, 0, 2},
};
// BRIBERING: the resonator, the exciter, the four knobs, then the Deluge's tuning, envelope, filters and level
constexpr DrumPanelControl kRingsPanel[kNumRingsPanel] = {
    {DKind::RINGS_MODEL, 0, 4},
    {DKind::RINGS_POLY, 0, 1},
    {DKind::SLOT, DC::RINGS_STRUCTURE},
    {DKind::SLOT, DC::RINGS_BRIGHTNESS},
    {DKind::SLOT, DC::RINGS_DAMPING},
    {DKind::SLOT, DC::RINGS_POSITION},
    {DKind::SLOT, DC::RINGS_BOW},
    {DKind::SLOT, DC::RINGS_DRIVE},
    {DKind::TRANSPOSE},
    {DKind::STANDARD, P::LOCAL_ENV_0_RELEASE},
    {DKind::STANDARD, P::LOCAL_LPF_FREQ},
    {DKind::STANDARD, P::LOCAL_HPF_FREQ},
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},
    {DKind::STANDARD, P::LOCAL_ENV_0_ATTACK},
};
// 303: the panel's knobs, the waveform, slide, the filter and its drive, the amp decay, then the level and sends
constexpr DrumPanelControl kTb303Panel[kNumTb303Panel] = {
    {DKind::TRANSPOSE},
    {DKind::STANDARD, P::LOCAL_LPF_FREQ},
    {DKind::STANDARD, P::LOCAL_LPF_RESONANCE},
    {DKind::STANDARD, kTb303EnvModParam},
    {DKind::STANDARD, kTb303DecayParam},
    {DKind::STANDARD, kTb303AccentParam},
    {DKind::STANDARD, kTb303WaveformParam},
    {DKind::STANDARD, kTb303SlideParam},
    {DKind::STANDARD, kTb303DriveParam},
    {DKind::STANDARD, kTb303AmpDecayParam},
    {DKind::TB_FILTER, 0, 2},
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},
    // 14 on: Shikaka Piranha (the Devil Fish mod's knobs, then its switches)
    {DKind::STANDARD, kTb303AccentDecayParam},
    {DKind::STANDARD, kTb303SoftAttackParam},
    {DKind::STANDARD, kTb303TrackingParam},
    {DKind::STANDARD, kTb303FilterFmParam},
    {DKind::TB_SWITCH, static_cast<int32_t>(deluge::gui::menu_item::tb303::FishSwitch::CLIPPER), 2},
    {DKind::TB_SWITCH, static_cast<int32_t>(deluge::gui::menu_item::tb303::FishSwitch::SWEEP), 2},
    {DKind::TB_SWITCH, static_cast<int32_t>(deluge::gui::menu_item::tb303::FishSwitch::ACCENT_SWEEP), 1},
    {DKind::TB_SWITCH, static_cast<int32_t>(deluge::gui::menu_item::tb303::FishSwitch::HI_RESO), 1},
    {DKind::TB_SWITCH, static_cast<int32_t>(deluge::gui::menu_item::tb303::FishSwitch::RANGE), 1},
    // 23, 24: the delay's time and its feedback (12 is its amount)
    {DKind::STANDARD, P::GLOBAL_DELAY_RATE},
    {DKind::UNPATCHED, P::UNPATCHED_DELAY_FEEDBACK},
};
// DX7: algorithm and feedback, then six operators (on, level, ratio, fine: built in drumPanelControl), then the LFO,
// transpose and the Deluge's level and sends. The voice keeps OP6 first: operator n is block 6 - n.
constexpr DrumPanelControl kDx7Head[2] = {{DKind::DX_STEP, 134, 31}, {DKind::DX_STEP, 135, 7}};
constexpr DrumPanelControl kDx7Tail[7] = {
    {DKind::DX_RANGE, 144, 48},
    {DKind::DX_RANGE, 137, 99},
    {DKind::DX_RANGE, 139, 99},
    {DKind::DX_RANGE, 140, 99},
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},
};
// The Deluge's own synth modes
#define DELUGE_ENVELOPES(e)                                                                                            \
	{DKind::STANDARD, P::LOCAL_ENV_##e##_ATTACK}, {DKind::STANDARD, P::LOCAL_ENV_##e##_DECAY},                         \
	    {DKind::STANDARD, P::LOCAL_ENV_##e##_SUSTAIN}, {                                                               \
		DKind::STANDARD, P::LOCAL_ENV_##e##_RELEASE                                                                    \
	}
constexpr DrumPanelControl kSubtractivePanel[kNumSubtractivePanel] = {
    {DKind::OSC_TYPE, 0, kLastPanelOscType},
    {DKind::TRANSPOSE, 0},
    {DKind::STANDARD, P::LOCAL_OSC_A_PHASE_WIDTH},
    {DKind::STANDARD, P::LOCAL_OSC_A_VOLUME},
    {DKind::OSC_TYPE, 1, kLastPanelOscType},
    {DKind::TRANSPOSE, 1},
    {DKind::STANDARD, P::LOCAL_OSC_B_PHASE_WIDTH},
    {DKind::STANDARD, P::LOCAL_OSC_B_VOLUME},
    {DKind::SYNC},
    {DKind::STANDARD, P::LOCAL_NOISE_VOLUME},
    {DKind::STANDARD, P::LOCAL_LPF_FREQ},
    {DKind::STANDARD, P::LOCAL_LPF_RESONANCE},
    {DKind::STANDARD, P::LOCAL_LPF_MORPH},
    {DKind::LPF_MODE, 0, kNumLPFModes},
    {DKind::STANDARD, P::LOCAL_HPF_FREQ},
    {DKind::STANDARD, P::LOCAL_HPF_RESONANCE},
    {DKind::HPF_MODE, 0, 3},
    DELUGE_ENVELOPES(0),
    DELUGE_ENVELOPES(1),
    {DKind::STANDARD, P::GLOBAL_LFO_FREQ_1},
    {DKind::LFO_TYPE, LFO1_ID, 6},
    {DKind::STANDARD, P::LOCAL_LFO_LOCAL_FREQ_1},
    {DKind::LFO_TYPE, LFO2_ID, 6},
    {DKind::MODFX_TYPE, 0, kNumModFXTypes - 1},
    {DKind::STANDARD, P::GLOBAL_MOD_FX_RATE},
    {DKind::STANDARD, P::GLOBAL_MOD_FX_DEPTH},
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_DELAY_RATE},
    {DKind::UNPATCHED, P::UNPATCHED_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},
    {DKind::UNPATCHED, P::UNPATCHED_PORTAMENTO},
    {DKind::UNISON_NUM, 0, 7},
    {DKind::UNISON_DETUNE},
};
constexpr DrumPanelControl kFmPanel[kNumFmPanel] = {
    {DKind::STANDARD, P::LOCAL_OSC_A_VOLUME},
    {DKind::TRANSPOSE, 0},
    {DKind::STANDARD, P::LOCAL_CARRIER_0_FEEDBACK},
    {DKind::STANDARD, P::LOCAL_OSC_B_VOLUME},
    {DKind::TRANSPOSE, 1},
    {DKind::STANDARD, P::LOCAL_CARRIER_1_FEEDBACK},
    {DKind::STANDARD, P::LOCAL_MODULATOR_0_VOLUME},
    {DKind::MOD_TRANSPOSE, 0},
    {DKind::STANDARD, P::LOCAL_MODULATOR_0_FEEDBACK},
    {DKind::STANDARD, P::LOCAL_MODULATOR_1_VOLUME},
    {DKind::MOD_TRANSPOSE, 1},
    {DKind::STANDARD, P::LOCAL_MODULATOR_1_FEEDBACK},
    {DKind::MOD2_DEST, 0, 1},
    DELUGE_ENVELOPES(0),
    DELUGE_ENVELOPES(1),
    {DKind::STANDARD, P::GLOBAL_LFO_FREQ_1},
    {DKind::LFO_TYPE, LFO1_ID, 6},
    {DKind::MODFX_TYPE, 0, kNumModFXTypes - 1},
    {DKind::STANDARD, P::GLOBAL_MOD_FX_RATE},
    {DKind::STANDARD, P::GLOBAL_MOD_FX_DEPTH},
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_DELAY_RATE},
    {DKind::UNPATCHED, P::UNPATCHED_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},
    {DKind::UNPATCHED, P::UNPATCHED_PORTAMENTO},
};
constexpr DrumPanelControl kRingmodPanel[kNumRingmodPanel] = {
    {DKind::OSC_TYPE, 0, kLastPanelOscType},
    {DKind::TRANSPOSE, 0},
    {DKind::STANDARD, P::LOCAL_OSC_A_PHASE_WIDTH},
    {DKind::OSC_TYPE, 1, kLastPanelOscType},
    {DKind::TRANSPOSE, 1},
    {DKind::STANDARD, P::LOCAL_OSC_B_PHASE_WIDTH},
    {DKind::SYNC},
    {DKind::STANDARD, P::LOCAL_NOISE_VOLUME},
    {DKind::STANDARD, P::LOCAL_LPF_FREQ},
    {DKind::STANDARD, P::LOCAL_LPF_RESONANCE},
    {DKind::STANDARD, P::LOCAL_LPF_MORPH},
    {DKind::LPF_MODE, 0, kNumLPFModes},
    {DKind::STANDARD, P::LOCAL_HPF_FREQ},
    {DKind::STANDARD, P::LOCAL_HPF_RESONANCE},
    DELUGE_ENVELOPES(0),
    DELUGE_ENVELOPES(1),
    {DKind::STANDARD, P::GLOBAL_LFO_FREQ_1},
    {DKind::LFO_TYPE, LFO1_ID, 6},
    {DKind::MODFX_TYPE, 0, kNumModFXTypes - 1},
    {DKind::STANDARD, P::GLOBAL_MOD_FX_RATE},
    {DKind::STANDARD, P::GLOBAL_MOD_FX_DEPTH},
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_DELAY_RATE},
    {DKind::UNPATCHED, P::UNPATCHED_DELAY_FEEDBACK},
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},
    {DKind::UNPATCHED, P::UNPATCHED_PORTAMENTO},
};
// BROOG, the panel left to right: the controllers, the oscillator bank, the mixer (FEEDBACK where EXTERNAL INPUT
// was), the modifiers, then the Bribe mods and the output
constexpr int32_t kBroogEnvMax = 1 << 30;                                     ///< 8 octaves
constexpr int32_t kBroogKybd = static_cast<int32_t>((int64_t{1} << 33) / 12); ///< 1 octave an octave
constexpr DrumPanelControl kBroogPanel[kNumBroogPanel] = {
    {DKind::UNPATCHED, P::UNPATCHED_PORTAMENTO},                                 // 0 glide
    {DKind::SLOT, DC::BROOG_MOD_MIX},                                            // 1 modulation mix
    {DKind::SLOT, DC::BROOG_MOD_AMOUNT},                                         // 2 modulation wheel
    {DKind::CHOICE, DP::BROOG_RANGE1, 5},                                        // 3 osc 1 range
    {DKind::CHOICE, DP::BROOG_WAVE1, 5},                                         // 4 osc 1 waveform
    {DKind::CHOICE, DP::BROOG_RANGE2, 5},                                        // 5 osc 2 range
    {DKind::SLOT, DC::BROOG_OSC2_FREQ},                                          // 6 osc 2 frequency
    {DKind::CHOICE, DP::BROOG_WAVE2, 5},                                         // 7 osc 2 waveform
    {DKind::CHOICE, DP::BROOG_RANGE3, 5},                                        // 8 osc 3 range
    {DKind::SLOT, DC::BROOG_OSC3_FREQ},                                          // 9 osc 3 frequency
    {DKind::CHOICE, DP::BROOG_WAVE3, 5},                                         // 10 osc 3 waveform
    {DKind::CHOICE, DP::BROOG_OSC_MOD, 1},                                       // 11 oscillator modulation
    {DKind::CHOICE, DP::BROOG_OSC3_KEYS, 1},                                     // 12 osc 3 control
    {DKind::SLOT, DC::BROOG_MIX1},                                               // 13 mixer osc 1
    {DKind::SLOT, DC::BROOG_MIX2},                                               // 14 mixer osc 2
    {DKind::SLOT, DC::BROOG_MIX3},                                               // 15 mixer osc 3
    {DKind::SLOT, DC::BROOG_NOISE},                                              // 16 mixer noise
    {DKind::CHOICE, DP::BROOG_PINK, 1},                                          // 17 white / pink
    {DKind::STANDARD, P::LOCAL_VOICE_FEEDBACK},                                  // 18 feedback (the ext input)
    {DKind::STANDARD, P::LOCAL_LPF_FREQ},                                        // 19 cutoff
    {DKind::STANDARD, P::LOCAL_LPF_RESONANCE},                                   // 20 emphasis
    {DKind::CABLE, P::LOCAL_LPF_FREQ, 0, PatchSource::ENVELOPE_1, kBroogEnvMax}, // 21 amount of contour
    {DKind::CHOICE, DP::BROOG_FILTER_MOD, 1},                                    // 22 filter modulation
    {DKind::KBD, 0, 3},                                                          // 23 keyboard control
    {DKind::STANDARD, P::LOCAL_ENV_1_ATTACK},                                    // 24 filter contour
    {DKind::ENV_DECAY, 1},                                                       // 25
    {DKind::STANDARD, P::LOCAL_ENV_1_SUSTAIN},                                   // 26
    {DKind::STANDARD, P::LOCAL_ENV_0_ATTACK},                                    // 27 loudness contour
    {DKind::ENV_DECAY, 0},                                                       // 28
    {DKind::STANDARD, P::LOCAL_ENV_0_SUSTAIN},                                   // 29
    {DKind::DECAY_SW, 0, 1},                                                     // 30 decay switch
    {DKind::STANDARD, P::LOCAL_LPF_MORPH},                                       // 31 Bribe mods: drive
    {DKind::SLOT, DC::BROOG_SLOP},                                               // 32 slop
    {DKind::CHOICE, DP::BROOG_SYNC, 1},                                          // 33 sync 2 > 1
    {DKind::SLOT, DC::BROOG_FM},                                                 // 34 FM 3 > 1
    {DKind::POLY, 0, 3},                                                         // 35 voice: auto, poly, mono, legato
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},                                 // 36 output level
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},                                 // 37 delay
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},                                  // 38 reverb
    {DKind::ROCKERS, 0, 15},                                                     // 39 mixer rockers (bits: off)
};
// BRIBERSAW: the hypersaw (osc 1, then osc 2), the filter and its envelope, the amp, the motion, the FX and the voice
constexpr DrumPanelControl kBribersawPanel[kNumBribersawPanel] = {
    {DKind::STANDARD, P::LOCAL_OSC_A_WAVE_INDEX},                                    // 0 detune
    {DKind::BS_HALF, P::LOCAL_OSC_A_PHASE_WIDTH},                                    // 1 shape
    {DKind::STANDARD, P::LOCAL_CARRIER_0_FEEDBACK},                                  // 2 shift
    {DKind::BS_SETTING, 0, 8},                                                       // 3 density (1 to 9)
    {DKind::BS_SETTING, 1},                                                          // 4 width
    {DKind::BS_SETTING, 2},                                                          // 5 sub
    {DKind::BS_SETTING, 3, 1},                                                       // 6 sub shape
    {DKind::TRANSPOSE, 0},                                                           // 7 tune
    {DKind::STANDARD, P::LOCAL_OSC_A_VOLUME},                                        // 8 level
    {DKind::BS_OSC2, 0, 1},                                                          // 9 osc 2 on
    {DKind::STANDARD, P::LOCAL_OSC_B_WAVE_INDEX},                                    // 10 detune
    {DKind::STANDARD, P::LOCAL_CARRIER_1_FEEDBACK},                                  // 11 shift
    {DKind::BS_SETTING, 4, 8},                                                       // 12 density
    {DKind::TRANSPOSE, 1},                                                           // 13 tune
    {DKind::STANDARD, P::LOCAL_OSC_B_VOLUME},                                        // 14 level
    {DKind::BS_HALF, P::LOCAL_OSC_B_PHASE_WIDTH},                                    // 15 shape
    {DKind::STANDARD, P::LOCAL_LPF_FREQ},                                            // 16 cutoff
    {DKind::STANDARD, P::LOCAL_LPF_RESONANCE},                                       // 17 resonance
    {DKind::STANDARD, P::LOCAL_LPF_MORPH},                                           // 18 drive
    {DKind::CABLE, P::LOCAL_LPF_FREQ, 0, PatchSource::ENVELOPE_1, kBroogEnvMax},     // 19 env amount
    {DKind::STANDARD, P::LOCAL_HPF_FREQ},                                            // 20 HPF
    DELUGE_ENVELOPES(0),                                                             // 21 to 24 amp
    DELUGE_ENVELOPES(1),                                                             // 25 to 28 filter env
    {DKind::STANDARD, P::LOCAL_LFO_LOCAL_FREQ_1},                                    // 29 LFO 2 rate
    {DKind::CABLE, P::LOCAL_OSC_A_WAVE_INDEX, 0, PatchSource::LFO_LOCAL_1, 1 << 29}, // 30 LFO 2 to detune
    {DKind::MODFX_TYPE, 0, kNumModFXTypes - 1},                                      // 31 mod FX
    {DKind::STANDARD, P::GLOBAL_MOD_FX_DEPTH},                                       // 32 depth
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},                                     // 33 delay
    {DKind::STANDARD, P::GLOBAL_DELAY_RATE},                                         // 34 delay rate
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},                                      // 35 reverb
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},                                     // 36 level
    {DKind::UNPATCHED, P::UNPATCHED_PORTAMENTO},                                     // 37 glide
    {DKind::POLY, 0, 3},                                                             // 38 voice
};
// CHIP: the chip osc (osc 1, then osc 2), noise, the filter and its envelope, the amp, the motion, the FX and the voice
constexpr DrumPanelControl kChipPanel[kNumChipPanel] = {
    {DKind::STANDARD, P::LOCAL_OSC_A_WAVE_INDEX},                                     // 0 wave
    {DKind::BS_HALF, P::LOCAL_OSC_A_PHASE_WIDTH},                                     // 1 duty
    {DKind::STANDARD, P::LOCAL_CARRIER_0_FEEDBACK},                                   // 2 sync
    {DKind::CHIP_SETTING, 0, dsp::Chip::kNumModels - 1},                              // 3 model
    {DKind::CHIP_SETTING, 1, dsp::Chip::kNumMacros - 1},                              // 4 macro
    {DKind::CHIP_SETTING, 2, dsp::Chip::kMaxSpeed},                                   // 5 speed
    {DKind::CHIP_SETTING, 3, 1},                                                      // 6 vol steps
    {DKind::TRANSPOSE, 0},                                                            // 7 tune
    {DKind::STANDARD, P::LOCAL_OSC_A_VOLUME},                                         // 8 level
    {DKind::CHIP_OSC2, 0, 1},                                                         // 9 osc 2 on
    {DKind::STANDARD, P::LOCAL_OSC_B_WAVE_INDEX},                                     // 10 wave
    {DKind::BS_HALF, P::LOCAL_OSC_B_PHASE_WIDTH},                                     // 11 duty
    {DKind::STANDARD, P::LOCAL_CARRIER_1_FEEDBACK},                                   // 12 sync
    {DKind::CHIP_SETTING, 4, dsp::Chip::kNumModels - 1},                              // 13 model
    {DKind::TRANSPOSE, 1},                                                            // 14 tune
    {DKind::STANDARD, P::LOCAL_OSC_B_VOLUME},                                         // 15 level
    {DKind::STANDARD, P::LOCAL_NOISE_VOLUME},                                         // 16 noise
    {DKind::STANDARD, P::LOCAL_LPF_FREQ},                                             // 17 cutoff
    {DKind::STANDARD, P::LOCAL_LPF_RESONANCE},                                        // 18 resonance
    {DKind::CABLE, P::LOCAL_LPF_FREQ, 0, PatchSource::ENVELOPE_1, kBroogEnvMax},      // 19 env amount
    {DKind::STANDARD, P::LOCAL_HPF_FREQ},                                             // 20 HPF
    DELUGE_ENVELOPES(0),                                                              // 21 to 24 amp
    DELUGE_ENVELOPES(1),                                                              // 25 to 28 filter env
    {DKind::STANDARD, P::LOCAL_LFO_LOCAL_FREQ_1},                                     // 29 LFO 2 rate
    {DKind::CABLE, P::LOCAL_OSC_A_PHASE_WIDTH, 0, PatchSource::LFO_LOCAL_1, 1 << 29}, // 30 LFO 2 to duty
    {DKind::CABLE, P::LOCAL_CARRIER_0_FEEDBACK, 0, PatchSource::ENVELOPE_1, 1 << 29}, // 31 env 2 to sync
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},                                      // 32 delay
    {DKind::STANDARD, P::GLOBAL_DELAY_RATE},                                          // 33 delay rate
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},                                       // 34 reverb
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},                                      // 35 level
    {DKind::UNPATCHED, P::UNPATCHED_PORTAMENTO},                                      // 36 glide
    {DKind::POLY, 0, 3},                                                              // 37 voice
    {DKind::STANDARD, P::LOCAL_LPF_MORPH},                                            // 38 filter mode (CHIP filter)
};
// BRASH101, the SH-101's panel left to right: CONTROLLER, MODULATOR, VCO, SOURCE MIXER, VCF, the two envelopes (the
// page writes both as the 101's one ENV, or the amp one as GATE), the voice (TRIG), the bender, the Bribe mods and the
// output. The PWM lever is the page's: it moves the PULSE WIDTH slider between the width (MAN) and the cables from LFO
// 1 or envelope 2.
constexpr DrumPanelControl kBrash101Panel[kNumBrash101Panel] = {
    {DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX},                                  // 0 volume
    {DKind::UNPATCHED, P::UNPATCHED_PORTAMENTO},                                  // 1 portamento
    {DKind::MASTER_TRANSPOSE},                                                    // 2 transpose
    {DKind::STANDARD, P::GLOBAL_LFO_FREQ_1},                                      // 3 LFO rate
    {DKind::LFO_TYPE, LFO1_ID, 6},                                                // 4 LFO wave
    {DKind::CABLE, P::LOCAL_PITCH_ADJUST, 0, PatchSource::LFO_GLOBAL_1, 1 << 30}, // 5 VCO mod
    {DKind::TRANSPOSE, 0},                                                        // 6 range
    {DKind::SLOT, DC::BRASH_PW},                                                  // 7 pulse width (MAN)
    {DKind::CABLE, deluge::dsp::drum_synth::kDrumControlParams[DC::BRASH_PW], 0, PatchSource::LFO_GLOBAL_1,
     1 << 30}, // 8 PWM from LFO
    {DKind::CABLE, deluge::dsp::drum_synth::kDrumControlParams[DC::BRASH_PW], 0, PatchSource::ENVELOPE_1,
     1 << 30},                                                                         // 9 PWM from ENV
    {DKind::SLOT, DC::BRASH_PULSE},                                                    // 10 mixer pulse
    {DKind::SLOT, DC::BRASH_SAW},                                                      // 11 saw
    {DKind::SLOT, DC::BRASH_SUB},                                                      // 12 sub
    {DKind::SLOT, DC::BRASH_NOISE},                                                    // 13 noise
    {DKind::CHOICE, DP::BRASH_SUB_MODE, 2},                                            // 14 sub osc switch
    {DKind::STANDARD, P::LOCAL_LPF_FREQ},                                              // 15 VCF freq
    {DKind::STANDARD, P::LOCAL_LPF_RESONANCE},                                         // 16 res
    {DKind::CABLE, P::LOCAL_LPF_FREQ, 0, PatchSource::ENVELOPE_1, kBroogEnvMax},       // 17 env
    {DKind::CABLE, P::LOCAL_LPF_FREQ, 0, PatchSource::LFO_GLOBAL_1, kBroogEnvMax / 2}, // 18 mod
    {DKind::CABLE, P::LOCAL_LPF_FREQ, 0, PatchSource::NOTE, kBroogKybd},               // 19 kybd
    DELUGE_ENVELOPES(0),                                                               // 20 to 23 VCA (amp)
    DELUGE_ENVELOPES(1),                                                               // 24 to 27 ENV
    {DKind::POLY, 0, 3},                                                               // 28 TRIG: mono / legato
    {DKind::CABLE, P::LOCAL_LPF_FREQ, 0, PatchSource::X, kBroogEnvMax / 2},            // 29 bender VCF
    {DKind::SLOT, DC::BRASH_SLOP},                                                     // 30 Bribe mods: slop
    {DKind::STANDARD, P::LOCAL_LPF_MORPH},                                             // 31 drive
    {DKind::LPF_MODE, 0, kNumLPFModes},                                                // 32 filter (101 / 106)
    {DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK},                                       // 33 delay
    {DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},                                        // 34 reverb
    {DKind::UNPATCHED, P::UNPATCHED_DELAY_FEEDBACK},                                   // 35 delay feedback
    {DKind::DELAY_TIME},                                                               // 36 delay time
};
/// KEYBOARD CONTROL's switches as tracking (CA-72's KEYBOARD_CONTROL: 1, 2, both), and back
constexpr float kBroogKbdShares[4] = {0.f, 0.3276f, 0.6486f, 0.9555f};
#undef DELUGE_ENVELOPES
#undef DRUM_PANEL_ROW
static_assert(kMaxDrumPanel <= kMaxPanelControls && kMaxDrumPanel <= 64);
uint16_t pendingDrum[kMaxDrumPanel];
uint64_t pendingDrumMask = 0;
uint8_t pendingDrumKind = 0; ///< The panel the waiting moves were made on
int32_t pendingDrumRow = -1; ///< Kit row to select (index in the clip's note rows)
struct PanelAudition {
	uint8_t row; ///< Note row index
	bool on;
};
constexpr int32_t kMaxPendingAuditions = 8;
PanelAudition pendingAuditions[kMaxPendingAuditions]; ///< Row key presses and releases, in order
int32_t numPendingAuditions = 0;
int32_t pendingTouchKind = -1; ///< Panel control just touched: select its gold knob pair (and open its pad)
int32_t pendingTouchId = 0;
bool pendingTouchShortcut = false;
int32_t ukPresetShown = 0; ///< The ULTRAKIK preset last loaded from the tablet (the engine doesn't keep which)
// Each drum panel control's standard drum layout slot (dsp::drum_synth::StandardSlot: its pad, MOD1 then MOD2 bottom
// up, then OSC1 for slots 16 to 19), or -1 for one that isn't on a layout pad. LXR's first 16 controls are its slots in
// order.
constexpr int8_t kTribeSlots[kNumTribePanel] = {5, 6,  3,  4, 7,  8,  9,  10, 11, 12, 1,
                                                0, 13, 14, 2, -1, -1, -1, -1, -1, -1};
constexpr int8_t kCycSlots[kNumCycPanel] = {5, 6, 3, 4, 0, 1, 7, 2, -1, -1, -1, -1, -1, -1};
constexpr int8_t kGinSlots[kNumGinPanel] = {8,  9,  10, 7, 4, 3,  5,  11, 12, 6,  13,
                                            14, 15, 1,  0, 2, -1, -1, -1, -1, -1, -1};
constexpr int8_t kUltrakikSlots[kNumUltrakikPanel] = {7,  3, 4,  13, 14, 16, 5,  6,  8,  9,  10, 11, 12,
                                                      17, 1, 18, 15, 0,  2,  19, -1, -1, -1, -1, -1, -1};
constexpr int8_t kXiaSlots[11] = {0, 1, 2, 5, 6, 7, 8, 9, 10, 11, -1};

/// Which table built panel a sound gets, or 0 (none, or BRUNO106 / BROPHET / WAVE, which have their own)
uint8_t drumPanelKind(Sound* sound) {
	namespace ds = deluge::dsp::drum_synth;
	const Source& source = sound->sources[0];
	if (source.oscType == OscType::DRUM_SYNTH) {
		const auto engine = source.drumPatch().engine();
		return ds::isTribe(engine)      ? 4
		       : ds::isCyc(engine)      ? 5
		       : ds::isLxr(engine)      ? 6
		       : ds::isGin(engine)      ? 7
		       : ds::isUltrakik(engine) ? 8
		       : ds::isXia(engine)      ? 9
		       : ds::isRings(engine)    ? 10
		       : ds::isBroog(engine)    ? 16
		       : ds::isBrash101(engine) ? 19
		                                : 0;
	}
	const SynthMode mode = sound->getSynthMode();
	if (mode == SynthMode::TB303) {
		return 11;
	}
	if (mode == SynthMode::FM) {
		return 14;
	}
	if (source.oscType == OscType::DX7) {
		return source.dxPatch != nullptr ? 12 : 0;
	}
	if (isWaveSound(sound)) {
		return 0; // The WAVE panel
	}
	// A sample or audio input (a kit's sample rows) has its own views
	if (source.oscType > OscType::ANALOG_SAW_2 && source.oscType != OscType::BRIBERSAW
	    && source.oscType != OscType::CHIP) {
		return 0;
	}
	if (mode == SynthMode::SUBTRACTIVE && source.oscType == OscType::BRIBERSAW) {
		return 17;
	}
	if (mode == SynthMode::SUBTRACTIVE && source.oscType == OscType::CHIP) {
		return 18;
	}
	return mode == SynthMode::RINGMOD ? 15 : 13;
}

constexpr int32_t drumPanelCount(uint8_t kind) {
	switch (kind) {
	case 4:
		return kNumTribePanel;
	case 5:
		return kNumCycPanel;
	case 6:
		return kNumLxrPanel;
	case 7:
		return kNumGinPanel;
	case 8:
		return kNumUltrakikPanel;
	case 9:
		return kNumXiaPanel;
	case 10:
		return kNumRingsPanel;
	case 11:
		return kNumTb303Panel;
	case 12:
		return kNumDx7Panel;
	case 13:
		return kNumSubtractivePanel;
	case 14:
		return kNumFmPanel;
	case 15:
		return kNumRingmodPanel;
	case 16:
		return kNumBroogPanel;
	case 17:
		return kNumBribersawPanel;
	case 18:
		return kNumChipPanel;
	case 19:
		return kNumBrash101Panel;
	default:
		return 0;
	}
}

// Every table built panel kind is accepted from Glass, and none past the last
static_assert(drumPanelCount(kLastTablePanel) > 0 && drumPanelCount(kLastTablePanel + 1) == 0);

/// A panel's control, as the sound's engine has it
DrumPanelControl drumPanelControl(Sound* sound, uint8_t kind, int32_t id) {
	using Engine = deluge::dsp::drum_synth::Engine;
	if (id < 0 || id >= drumPanelCount(kind)) {
		return {DKind::NONE};
	}
	const Engine engine = sound->sources[0].drumPatch().engine();
	switch (kind) {
	case 4:
		return kTribePanel[id];
	case 5:
		return kCycPanel[id];
	case 6:
		if (id >= 16) {
			return kDrumRow[id - 16];
		}
		return engine == Engine::SNARE   ? kLxrSnarePanel[id]
		       : engine == Engine::METAL ? kLxrMetalPanel[id]
		                                 : kLxrDrumPanel[id];
	case 7:
		return kGinPanel[id];
	case 8:
		return kUltrakikPanel[id];
	case 9:
		if (id >= 11) {
			return kDrumRow[id - 11];
		}
		return engine == Engine::IIA ? kXiaIiaPanel[id] : kXiaTiaPanel[id];
	case 10:
		return kRingsPanel[id];
	case 11:
		return kTb303Panel[id];
	case 12: {
		if (id < 2) {
			return kDx7Head[id];
		}
		if (id >= 26) {
			return kDx7Tail[id - 26];
		}
		const int32_t n = (id - 2) / 4; // Operator 1 to 6, from 0
		const int32_t block = 5 - n;    // Its place in the voice: OP6 first
		switch ((id - 2) % 4) {
		case 0:
			return {DKind::DX_OP, block};
		case 1:
			return {DKind::DX_RANGE, block * 21 + 16, 99};
		case 2:
			return {DKind::DX_RANGE, block * 21 + 18, 31};
		default:
			return {DKind::DX_RANGE, block * 21 + 19, 99};
		}
	}
	case 13:
		return kSubtractivePanel[id];
	case 14:
		return kFmPanel[id];
	case 16:
		return kBroogPanel[id];
	case 17:
		return kBribersawPanel[id];
	case 18:
		return kChipPanel[id];
	case 19:
		return kBrash101Panel[id];
	default:
		return kRingmodPanel[id];
	}
}

int32_t drumSlotOf(const DrumPanelControl& c) {
	return c.kind == DKind::LXR ? deluge::dsp::drum_synth::lxrControlSlot(static_cast<DP::Param>(c.param)) : c.param;
}

int32_t transposeToPanel(int32_t t) {
	t = std::clamp<int32_t>(t, -kDrumTranspose, kDrumTranspose);
	return ((t + kDrumTranspose) * kPanelMax + kDrumTranspose) / (2 * kDrumTranspose);
}
int32_t transposeFromPanel(int32_t pos) {
	return (pos * 2 * kDrumTranspose + kPanelMax / 2) / kPanelMax - kDrumTranspose;
}

/// Sync menu option from a type and level (as SyncLevel::syncTypeAndLevelToMenuOption)
int32_t syncOption(SyncType type, SyncLevel level) {
	if (level == SYNC_LEVEL_NONE) {
		return 0;
	}
	return std::clamp<int32_t>(static_cast<int32_t>(type)
	                               + (static_cast<int32_t>(level) - (type != SYNC_TYPE_EVEN ? 1 : 0)),
	                           0, NUM_SYNC_VALUES - 1);
}
int32_t panelFromSteps(int32_t value, int32_t max) {
	return (std::clamp<int32_t>(value, 0, max) * kPanelMax + max / 2) / max;
}
int32_t stepsFromPanel(int32_t pos, int32_t max) {
	return (std::clamp<int32_t>(pos, 0, kPanelMax) * max + kPanelMax / 2) / kPanelMax;
}

/// One control's position, as the sound has it
/// The stutter settings a sound plays with: its own, or the song's while it follows the song (as its rate knob does)
StutterConfig& stutterConfigOf(Sound* sound) {
	return sound->stutterConfig.useSongStutter ? currentSong->globalEffectable.stutterConfig : sound->stutterConfig;
}

float deluge::dsp::reverb::Massive::Extra::* massiveField(int32_t param) {
	using E = deluge::dsp::reverb::Massive::Extra;
	switch (param) {
	case 0:
		return &E::feedback;
	case 1:
		return &E::warp;
	case 2:
		return &E::density;
	case 3:
		return &E::modRate;
	default:
		return &E::modDepth;
	}
}

/// BROOG's mixer volumes in rocker order (osc 1, 2, 3, noise)
constexpr DC::Slot kBroogRockerSlots[4] = {DC::BROOG_MIX1, DC::BROOG_MIX2, DC::BROOG_MIX3, DC::BROOG_NOISE};
/// A BROOG mixer volume, 0-127 as its menu shows it
int32_t broogMixValue(ParamManagerForTimeline* params, int32_t rocker) {
	const int32_t raw =
	    params->getPatchedParamSet()->getValue(deluge::dsp::drum_synth::kDrumControlParams[kBroogRockerSlots[rocker]]);
	return std::clamp<int32_t>((DC::toKnob(raw) + 0x80) >> 8, 0, 127);
}
/// The rockers as the panel shows them: off where the volume is 0, or where an old song's rocker bit is set
int32_t broogRockers(Sound* sound, ParamManagerForTimeline* params) {
	int32_t bits = sound->sources[0].drumPatch().get(DP::BROOG_MIX_OFF);
	for (int32_t i = 0; i < 4; i++) {
		if (broogMixValue(params, i) == 0) {
			bits |= 1 << i;
		}
	}
	return bits & 15;
}

int32_t readControl(Sound* sound, ParamManagerForTimeline* params, const DrumPanelControl& c) {
	PatchedParamSet* patched = params->getPatchedParamSet();
	UnpatchedParamSet* unpatched = params->getUnpatchedParamSet();
	const auto& patch = sound->sources[0].drumPatch();
	DxPatch* dx = sound->sources[0].dxPatch;
	{
		int32_t pos = 0;
		switch (c.kind) {
		case DKind::NONE:
			break;
		case DKind::SLOT:
		case DKind::LXR:
			pos = panelFromControl(patched->getValue(deluge::dsp::drum_synth::kDrumControlParams[drumSlotOf(c)]));
			break;
		case DKind::CHOICE:
			pos = std::min<int32_t>(deluge::bribe::switchRead(params, patch, static_cast<DP::Param>(c.param)), c.max);
			break;
		case DKind::NUMBER:
			pos = panelFromByte(patch.get(static_cast<DP::Param>(c.param)));
			break;
		case DKind::TRANSPOSE:
			pos = transposeToPanel(sound->sources[c.param].transpose);
			break;
		case DKind::STANDARD:
			pos = panelFromStandard(patched->getValue(c.param));
			break;
		case DKind::DELAY_TIME:
			pos = kPanelMax - panelFromStandard(patched->getValue(P::GLOBAL_DELAY_RATE));
			break;
		case DKind::UNPATCHED:
			if (c.param == P::UNPATCHED_COMPRESSOR_THRESHOLD) {
				// 0 (off) to full: the whole knob, where the standard mapping put off at its middle
				pos = unpatched != nullptr ? std::clamp<int32_t>(unpatched->getValue(c.param) >> 17, 0, kPanelMax) : 0;
				break;
			}
			pos = unpatched != nullptr ? panelFromStandard(unpatchedShown(unpatched, patched, c.param)) : 0;
			break;
		case DKind::MOD_TRANSPOSE:
			pos = transposeToPanel(sound->modulatorTranspose[c.param]);
			break;
		case DKind::OSC_TYPE:
			pos = std::min<int32_t>(util::to_underlying(sound->sources[c.param].oscType), c.max);
			break;
		case DKind::SYNC:
			pos = sound->oscillatorSync ? 1 : 0;
			break;
		case DKind::LPF_MODE:
			pos = std::min<int32_t>(util::to_underlying(sound->lpfMode), kNumLPFModes);
			break;
		case DKind::CABLE:
			pos = panelFromAmount(std::abs(cableAmount(cablesOf(params), c.source, c.param)), c.amount);
			break;
		case DKind::KBD: {
			// The nearest of the switches' settings
			const float share = static_cast<float>(cableAmount(cablesOf(params), PatchSource::NOTE, P::LOCAL_LPF_FREQ))
			                    / static_cast<float>(kBroogKybd);
			int32_t best = 0;
			for (int32_t k = 1; k < 4; k++) {
				if (std::abs(share - kBroogKbdShares[k]) < std::abs(share - kBroogKbdShares[best])) {
					best = k;
				}
			}
			pos = best;
			break;
		}
		case DKind::ROCKERS:
			pos = broogRockers(sound, params);
			break;

		case DKind::DECAY_SW:
			pos = patch.get(DP::BROOG_DECAY_SW) != 0;
			break;
		case DKind::ENV_DECAY:
			pos = panelFromStandard(patched->getValue(P::LOCAL_ENV_0_DECAY + c.param));
			break;
		case DKind::HPF_MODE:
			pos = std::clamp<int32_t>(util::to_underlying(sound->hpfMode) - kFirstHPFMode, 0, 3);
			break;
		case DKind::LFO_TYPE:
			pos = std::min<int32_t>(util::to_underlying(sound->lfoConfig[c.param].waveType), c.max);
			break;
		case DKind::MODFX_TYPE:
			pos = std::min<int32_t>(util::to_underlying(sound->getModFXType()), c.max);
			break;
		case DKind::UNISON_NUM:
			pos = std::clamp<int32_t>(sound->numUnison - 1, 0, c.max);
			break;
		case DKind::UNISON_DETUNE:
			pos = (std::clamp<int32_t>(sound->unisonDetune, 0, 50) * kPanelMax + 25) / 50;
			break;
		case DKind::MOD2_DEST:
			pos = sound->modulator1ToModulator0 ? 1 : 0;
			break;
		case DKind::TB_FILTER:
			pos = std::min<int32_t>(util::to_underlying(sound->tb303FilterMode), c.max);
			break;
		case DKind::TB_SWITCH:
			pos = std::min<int32_t>(deluge::gui::menu_item::tb303::fishSwitchValue(
			                            sound, static_cast<deluge::gui::menu_item::tb303::FishSwitch>(c.param)),
			                        c.max);
			break;
		case DKind::DX_STEP:
			pos = dx != nullptr ? std::min<int32_t>(dx->params[c.param], c.max) : 0;
			break;
		case DKind::DX_RANGE:
			pos = dx != nullptr ? (std::min<int32_t>(dx->params[c.param], c.max) * kPanelMax + c.max / 2) / c.max : 0;
			break;
		case DKind::DX_OP:
			pos = (dx != nullptr && dx->opSwitch(c.param)) ? 1 : 0;
			break;
		case DKind::UK_PRESET:
			pos = std::clamp<int32_t>(ukPresetShown, 0, c.max);
			break;
		case DKind::XIA_VARIANT:
			pos = std::min<int32_t>(patch.get(DP::XIA_VARIANT), c.max);
			break;
		case DKind::RINGS_MODEL:
			pos = std::min<int32_t>(patch.get(DP::RINGS_MODEL), c.max);
			break;
		case DKind::RINGS_POLY:
			pos = patch.get(DP::RINGS_POLY) != 0 ? 1 : 0;
			break;
		case DKind::MASTER_TRANSPOSE:
			pos = transposeToPanel(sound->transpose);
			break;
		case DKind::POLY:
			pos = std::min<int32_t>(util::to_underlying(sound->polyphonic), c.max);
			break;
		case DKind::PRIORITY:
			pos = std::min<int32_t>(util::to_underlying(sound->voicePriority), c.max);
			break;
		case DKind::FILTER_ROUTE:
			pos = std::min<int32_t>(util::to_underlying(sound->filterRoute), c.max);
			break;
		case DKind::LFO_SYNC:
			pos = syncOption(sound->lfoConfig[c.param].syncType, sound->lfoConfig[c.param].syncLevel);
			break;
		case DKind::DELAY_SYNC:
			pos = syncOption(sound->delay.syncType, sound->delay.syncLevel);
			break;
		case DKind::DELAY_PINGPONG:
			pos = sound->delay.pingPong ? 1 : 0;
			break;
		case DKind::DELAY_ANALOG:
			pos = sound->delay.analog ? 1 : 0;
			break;
		case DKind::CRUSH_TYPE:
			pos = std::min<int32_t>(util::to_underlying(sound->crushType), c.max);
			break;
		case DKind::SAT_TYPE:
			pos = std::min<int32_t>(util::to_underlying(sound->saturation.type), c.max);
			break;
		case DKind::CLIP_TYPE:
			pos = std::min<int32_t>(util::to_underlying(currentSong->masterClip.type), c.max);
			break;
		case DKind::CLIP_DRIVE:
			pos = std::clamp<int32_t>(currentSong->masterClip.driveDb, 0, deluge::dsp::MasterClip::kMaxDriveDb);
			break;
		case DKind::CLIP_CEIL:
			pos = std::clamp<int32_t>(currentSong->masterClip.ceilingDb - deluge::dsp::MasterClip::kMinCeilingDb, 0,
			                          -deluge::dsp::MasterClip::kMinCeilingDb);
			break;
		case DKind::SIDECHAIN_SEND:
			pos = panelFromSteps(
			    static_cast<int32_t>((static_cast<uint64_t>(sound->sideChainSendLevel) * 50 + 1073741824) >> 31), 50);
			break;
		case DKind::REVERB: {
			const float f = c.param == 0   ? AudioEngine::reverb.getRoomSize()
			                : c.param == 1 ? AudioEngine::reverb.getDamping()
			                : c.param == 2 ? AudioEngine::reverb.getWidth()
			                : c.param == 3 ? AudioEngine::reverb.getHPF()
			                               : AudioEngine::reverb.getLPF();
			pos = panelFromSteps(static_cast<int32_t>(std::round(f * 50)), 50);
			break;
		}
		case DKind::REVERB_MODEL:
			pos = std::min<int32_t>(util::to_underlying(AudioEngine::reverb.getModel()), c.max);
			break;
		case DKind::REVERB_EXTRA:
			pos = panelFromSteps(
			    static_cast<int32_t>(std::round(AudioEngine::reverb.getMassiveExtra().*massiveField(c.param) * 50)),
			    50);
			break;
		case DKind::STUTTER_MODE:
			pos = std::min<int32_t>(util::to_underlying(stutterConfigOf(sound).mode), c.max);
			break;
		case DKind::STUTTER_VARIATION:
			pos = std::min<int32_t>(stutterConfigOf(sound).variation, c.max);
			break;
		case DKind::STUTTER_MIX:
			pos = panelFromSteps(std::min<int32_t>(stutterConfigOf(sound).mix, 50), 50);
			break;
		case DKind::STUTTER_QUANTIZE:
			pos = stutterConfigOf(sound).quantized ? 1 : 0;
			break;
		case DKind::COMP_MODE:
			pos = std::min<int32_t>(util::to_underlying(sound->compressor.getMode()), c.max);
			break;
		case DKind::COMP_VALUE: {
			const RMSFeedbackCompressor& comp = sound->compressor;
			const q31_t knob = c.param == 0   ? comp.getRatio()
			                   : c.param == 1 ? comp.getAttack()
			                   : c.param == 2 ? comp.getRelease()
			                   : c.param == 3 ? comp.getBlend()
			                                  : comp.getSidechain();
			pos = panelFromSteps(std::clamp<int32_t>((knob == ONE_Q31) ? kMaxKnobPos : (knob >> 24), 0, kMaxKnobPos),
			                     kMaxKnobPos);
			break;
		}
		case DKind::STUTTER_DIRECTION: {
			const StutterConfig& st = sound->stutterConfig;
			pos = st.useSongStutter ? 0 : st.reversed ? (st.pingPong ? 4 : 2) : (st.pingPong ? 3 : 1);
			break;
		}
		case DKind::UNISON_SPREAD:
			pos = panelFromSteps(sound->unisonStereoSpread, 50);
			break;
		case DKind::PAN_SPREAD:
			pos = panelFromSteps(sound->voiceStereoSpread, kMaxVoiceStereoSpread);
			break;
		case DKind::BS_SETTING: {
			const Source& source = sound->sources[c.param >> 2];
			switch (c.param & 3) {
			case 0:
				pos = source.bsDensity - 1;
				break;
			case 1:
				pos = panelFromSteps(source.bsWidth, deluge::dsp::Bribersaw::kMaxWidth);
				break;
			case 2:
				pos = panelFromSteps(source.bsSub, deluge::dsp::Bribersaw::kMaxSub);
				break;
			default:
				pos = source.bsSubSquare;
				break;
			}
			break;
		}
		case DKind::BS_HALF:
			pos = std::clamp<int32_t>(patched->getValue(c.param) >> 17, 0, kPanelMax);
			break;
		case DKind::BS_OSC2:
			pos = sound->sources[1].oscType == OscType::BRIBERSAW ? 1 : 0;
			break;
		case DKind::CHIP_SETTING: {
			const Source& source = sound->sources[c.param >> 2];
			switch (c.param & 3) {
			case 0:
				pos = source.chipModel;
				break;
			case 1:
				pos = source.chipMacro;
				break;
			case 2:
				pos = source.chipSpeed;
				break;
			default:
				pos = source.chipVolSteps;
				break;
			}
			break;
		}
		case DKind::CHIP_OSC2:
			pos = sound->sources[1].oscType == OscType::CHIP ? 1 : 0;
			break;
		}
		return pos;
	}
}

int32_t readDrumPanel(Sound* sound, ParamManagerForTimeline* params, uint8_t kind, int32_t* v) {
	const int32_t count = drumPanelCount(kind);
	for (int32_t id = 0; id < count; id++) {
		v[id] = readControl(sound, params, drumPanelControl(sound, kind, id));
	}
	return count;
}

/// After a panel's controls: the voice (TRIBE: kick, snare, clap, tom, rim, hat, cymbal, cowbell; CYC: kik, snr, metal,
/// perc, tone, chord, vtg snr, clap; LXR: kick / tom, snare, cymbal / hat; XIA: DXIA 0, DIIA 1; BRIBERING: its model;
/// 303: 1 for 303 V2; others 0), then the kit's rows that get this panel: how many, which one is being edited (127:
/// none), and each one's note row index and name (a synth sends none), then a name (DX7: the voice's; others empty).
int32_t putDrumPanelExtras(uint8_t* out, Sound* sound, uint8_t kind) {
	using Engine = deluge::dsp::drum_synth::Engine;
	const Engine engine = sound->sources[0].drumPatch().engine();
	int32_t i = 0;
	out[i++] = kind == 4    ? static_cast<int32_t>(engine) - static_cast<int32_t>(Engine::TR_KICK)
	           : kind == 5  ? static_cast<int32_t>(engine) - static_cast<int32_t>(Engine::CYC_KIK)
	           : kind == 6  ? static_cast<int32_t>(engine)
	           : kind == 9  ? (engine == Engine::IIA ? 1 : 0)
	           : kind == 10 ? std::min<int32_t>(sound->sources[0].drumPatch().get(DP::RINGS_MODEL), 4)
	           : kind == 11 ? (sound->tb303V2 ? 1 : 0)
	                        : 0;
	const int32_t countAt = i++;
	const int32_t selectedAt = i++;
	out[countAt] = 0;
	out[selectedAt] = 127;
	InstrumentClip* clip = currentKitClip();
	int32_t n = 0;
	for (int32_t r = 0; clip != nullptr && r < clip->noteRows.getNumElements() && n < kPanelRowsMax && r < 128; r++) {
		NoteRow* row = clip->noteRows.getElement(r);
		if (row == nullptr || row->drum == nullptr || row->drum->type != DrumType::SOUND) {
			continue;
		}
		auto* rowSound = static_cast<SoundDrum*>(row->drum);
		if (drumPanelKind(rowSound) != kind) {
			continue;
		}
		if (static_cast<Sound*>(rowSound) == sound) {
			out[selectedAt] = n;
		}
		out[i++] = r;
		char name[kPanelRowNameMax + 1];
		strncpy(name, rowSound->drumName.c_str(), kPanelRowNameMax);
		name[kPanelRowNameMax] = 0;
		i += putName(out + i, name);
		n++;
	}
	out[countAt] = n;
	char voice[11] = {};
	if (kind == 12 && sound->sources[0].dxPatch != nullptr) {
		for (int32_t k = 0; k < 10; k++) {
			voice[k] = static_cast<char>(sound->sources[0].dxPatch->params[145 + k]);
		}
	}
	i += putName(out + i, voice);
	return i;
}

/// A drum engine's preset or variant, set up as its menus do it: the row (envelopes, tuning, filters), the engine's
/// settings, its controls and its gold knobs. The Deluge's own helpers for this work on the sound editor's sound, so
/// this is the same, through the panel's model stack.
void panelRowSetup(ModelStackWithThreeMainThings* modelStack, Sound* sound, ParamManagerForTimeline* params,
                   const deluge::dsp::drum_synth::RowSetup& row) {
	sound->killAllVoices();
	sound->polyphonic = row.choke ? PolyphonyMode::CHOKE : PolyphonyMode::AUTO;
	sound->sources[0].transpose = row.transpose;
	sound->sources[0].setCents(row.cents);
	if (row.kick) {
		sound->sideChainSendLevel = Sound::kSideChainSendFull;
	}
	else if (sound->sideChainSendLevel == Sound::kSideChainSendFull) {
		sound->sideChainSendLevel = 0;
	}
	auto user = [&](int32_t p, int32_t value) { setPatched(modelStack, p, getParamFromUserValue(p, value)); };
	user(P::LOCAL_ENV_0_ATTACK, 0);
	user(P::LOCAL_ENV_0_DECAY, row.decay);
	user(P::LOCAL_ENV_0_SUSTAIN, row.sustain);
	user(P::LOCAL_ENV_0_RELEASE, row.release);
	user(P::LOCAL_ENV_1_ATTACK, 0);
	user(P::LOCAL_ENV_1_DECAY, row.env2Decay);
	user(P::LOCAL_ENV_1_SUSTAIN, 0);
	user(P::LOCAL_ENV_1_RELEASE, 0);
	setCable(modelStack, PatchSource::ENVELOPE_1, P::LOCAL_PITCH_ADJUST,
	         getParamFromUserValue(P::PATCH_CABLE, row.pitchCable));
	setPatched(modelStack, P::LOCAL_LPF_FREQ, INT32_MAX);
	setPatched(modelStack, P::LOCAL_LPF_RESONANCE, INT32_MIN);
	if (row.hpf >= 0) {
		user(P::LOCAL_HPF_FREQ, row.hpf);
	}
	else {
		setPatched(modelStack, P::LOCAL_HPF_FREQ, INT32_MIN);
	}
	setPatched(modelStack, P::LOCAL_HPF_RESONANCE, INT32_MIN);
	setPatched(modelStack, P::LOCAL_OSC_A_VOLUME, INT32_MAX);
	setPatched(modelStack, P::LOCAL_OSC_B_VOLUME, INT32_MIN);
	setPatched(modelStack, P::LOCAL_NOISE_VOLUME, INT32_MIN);
	setPatched(modelStack, P::LOCAL_OSC_A_PITCH_ADJUST, 0);
	setPatched(modelStack, P::LOCAL_PITCH_ADJUST, 0);
	char memory[MODEL_STACK_MAX_SIZE];
	sound->recalculateAllVoicePhaseIncrements(panelModelStack(memory, sound, params)->addSoundFlags());
}

void panelSetControls(ModelStackWithThreeMainThings* modelStack, const DC& controls) {
	for (int32_t s = 0; s < DC::NUM_SLOTS; s++) {
		setPatched(modelStack, deluge::dsp::drum_synth::kDrumControlParams[s], controls.values[s]);
	}
}

/// BRIBERING's strings per voice, as its Poly menu sets them (see setRingsVoiceLimit)
void panelRingsVoiceLimit(Sound* sound) {
	namespace rings = deluge::dsp::drum_synth::rings;
	const auto& patch = sound->sources[0].drumPatch();
	const auto m = static_cast<rings::Model>(patch.get(DP::RINGS_MODEL));
	if (m == rings::Model::SYMPATHETIC || m == rings::Model::CHORD) {
		sound->maxVoiceCount = (patch.get(DP::RINGS_POLY) != 0) ? 2 : 4;
	}
	else if (sound->maxVoiceCount == 2 || sound->maxVoiceCount == 4) {
		sound->maxVoiceCount = 8;
	}
}

void applyControl(ModelStackWithThreeMainThings* modelStack, Sound* sound, ParamManagerForTimeline* params,
                  const DrumPanelControl& c, int32_t pos) {
	namespace ds = deluge::dsp::drum_synth;
	// Only the drum engine controls make the drum patch: a synth's settings never give it one
	auto patch = [&]() -> ds::Patch& { return sound->sources[0].editDrumPatch(); };
	DxPatch* dx = sound->sources[0].dxPatch;
	pos = std::clamp<int32_t>(pos, 0, kPanelMax);
	char memory[MODEL_STACK_MAX_SIZE];
	auto flags = [&]() { return panelModelStack(memory, sound, params)->addSoundFlags(); };
	switch (c.kind) {
	case DKind::NONE:
		break;
	case DKind::SLOT:
	case DKind::LXR:
		setPatched(modelStack, ds::kDrumControlParams[drumSlotOf(c)], DC::fromKnob(controlKnobFromPanel(pos)));
		break;
	case DKind::CHOICE:
		// A switch on a param writes both (see dsp::drum_synth::switchSlot)
		deluge::bribe::switchWrite(modelStack, sound, static_cast<DP::Param>(c.param), std::min<int32_t>(pos, c.max));
		break;
	case DKind::NUMBER:
		patch().set(static_cast<DP::Param>(c.param), byteFromPanel(pos));
		break;
	case DKind::TRANSPOSE: {
		Source& source = sound->sources[c.param];
		const int32_t transpose = transposeFromPanel(pos);
		if (source.transpose != transpose) {
			source.transpose = transpose;
			sound->recalculateAllVoicePhaseIncrements(flags());
		}
		break;
	}
	case DKind::STANDARD:
		setPatched(modelStack, c.param, standardFromPanel(pos));
		break;
	case DKind::DELAY_TIME:
		setPatched(modelStack, P::GLOBAL_DELAY_RATE, standardFromPanel(kPanelMax - pos));
		break;
	case DKind::UNPATCHED:
		setUnpatched(modelStack, c.param,
		             (c.param == P::UNPATCHED_COMPRESSOR_THRESHOLD)
		                 ? (pos >= kPanelMax ? INT32_MAX : static_cast<int32_t>(pos) << 17)
		                 : standardFromPanel(pos));
		break;
	case DKind::MOD_TRANSPOSE: {
		const int32_t transpose = transposeFromPanel(pos);
		if (sound->modulatorTranspose[c.param] != transpose) {
			sound->setModulatorTranspose(c.param, transpose, flags());
		}
		break;
	}
	case DKind::OSC_TYPE: {
		// Only the plain waves, BRIBERSAW and CHIP: a wavetable or a sample needs a file, picked on the Deluge
		if (pos > util::to_underlying(OscType::ANALOG_SAW_2) && pos != util::to_underlying(OscType::BRIBERSAW)
		    && pos != util::to_underlying(OscType::CHIP)) {
			break;
		}
		Source& source = sound->sources[c.param];
		const OscType from = source.oscType;
		const auto to = static_cast<OscType>(pos);
		if (from == to) {
			break;
		}
		// As the osc type menu: voices go before leaving a sample, wavetable or other engine
		if (from > OscType::ANALOG_SAW_2 && from != OscType::BRIBERSAW && from != OscType::CHIP) {
			sound->killAllVoices();
		}
		source.setOscType(to);
		if (from == OscType::SQUARE || to == OscType::SQUARE) {
			sound->setupPatchingForAllParamManagers(currentSong);
		}
		break;
	}
	case DKind::SYNC:
		sound->oscillatorSync = pos != 0;
		break;
	case DKind::LPF_MODE:
		sound->lpfMode = (pos >= kNumLPFModes) ? FilterMode::OFF : static_cast<FilterMode>(pos);
		break;
	case DKind::CABLE: {
		const int32_t now = cableAmount(cablesOf(params), c.source, c.param);
		const int32_t amount = amountFromPanel(pos, c.amount);
		setCable(modelStack, c.source, c.param, now < 0 ? -amount : amount);
		break;
	}
	case DKind::KBD:
		setCable(modelStack, PatchSource::NOTE, P::LOCAL_LPF_FREQ,
		         static_cast<int32_t>(kBroogKbdShares[std::min<int32_t>(pos, 3)] * static_cast<float>(kBroogKybd)));
		break;
	case DKind::ROCKERS: {
		// A rocker switched off sets its volume to 0; switched on, it clears an old song's rocker bit and brings a
		// volume at 0 back to full. The firmware keeps no rocker state of its own: the volume is the switch.
		const int32_t was = broogRockers(sound, params);
		auto& patch = sound->sources[0].editDrumPatch();
		for (int32_t i = 0; i < 4; i++) {
			const bool off = (pos >> i) & 1;
			if (off == (((was >> i) & 1) != 0)) {
				continue;
			}
			const int32_t param = deluge::dsp::drum_synth::kDrumControlParams[kBroogRockerSlots[i]];
			if (off) {
				setPatched(modelStack, param, DC::fromValue(0));
			}
			else {
				patch.set(DP::BROOG_MIX_OFF, patch.get(DP::BROOG_MIX_OFF) & ~(1 << i));
				if (broogMixValue(params, i) == 0) {
					setPatched(modelStack, param, DC::fromValue(127));
				}
			}
		}
		break;
	}
	case DKind::DECAY_SW: {
		// On: each envelope releases at its decay's time, as the instrument's contours fall at DECAY's rate. Off: a
		// quick fall, as its switch's resistor makes it
		deluge::bribe::broogSetDecaySwitch(modelStack, sound, pos != 0); // As the Deluge's DECAY SW
		break;
	}
	case DKind::ENV_DECAY: {
		const int32_t value = standardFromPanel(pos);
		setPatched(modelStack, P::LOCAL_ENV_0_DECAY + c.param, value);
		if (sound->sources[0].drumPatch().get(DP::BROOG_DECAY_SW) != 0) {
			setPatched(modelStack, P::LOCAL_ENV_0_RELEASE + c.param, value);
		}
		break;
	}
	case DKind::HPF_MODE:
		sound->hpfMode = static_cast<FilterMode>(std::min<int32_t>(pos, 3) + kFirstHPFMode);
		break;
	case DKind::LFO_TYPE:
		sound->lfoConfig[c.param].waveType = static_cast<LFOType>(std::min<int32_t>(pos, c.max));
		sound->resyncGlobalLFOs(); // As the LFO type menu does
		break;
	case DKind::MODFX_TYPE: {
		const auto type = static_cast<ModFXType>(std::min<int32_t>(pos, c.max));
		if (type != sound->getModFXType() && !sound->setModFXType(type)) {
			display->displayError(Error::INSUFFICIENT_RAM);
		}
		break;
	}
	case DKind::UNISON_NUM: {
		const int32_t n = std::min<int32_t>(pos, c.max) + 1;
		if (n != sound->numUnison) {
			sound->setNumUnison(n, flags());
		}
		break;
	}
	case DKind::UNISON_DETUNE: {
		const int32_t d = (pos * 50 + kPanelMax / 2) / kPanelMax;
		if (d != sound->unisonDetune) {
			sound->setUnisonDetune(d, flags());
		}
		break;
	}
	case DKind::MOD2_DEST:
		sound->modulator1ToModulator0 = pos != 0;
		break;
	case DKind::TB_FILTER:
		sound->tb303FilterMode = static_cast<deluge::dsp::tb303::FilterMode>(std::min<int32_t>(pos, c.max));
		break;
	case DKind::TB_SWITCH:
		deluge::gui::menu_item::tb303::setFishSwitch(
		    sound, static_cast<deluge::gui::menu_item::tb303::FishSwitch>(c.param), std::min<int32_t>(pos, c.max));
		break;
	case DKind::DX_STEP:
	case DKind::DX_RANGE: {
		if (dx == nullptr) {
			break;
		}
		const int32_t value =
		    c.kind == DKind::DX_STEP ? std::min<int32_t>(pos, c.max) : (pos * c.max + kPanelMax / 2) / kPanelMax;
		if (dx->params[c.param] != value) {
			dx->params[c.param] = value;
			if (c.param == 134 || c.param == 135) {
				dx->updateEngineMode(); // As the DX7 menu: algorithms 4 and 6 with feedback need the MkI core
			}
			sound->sources[0].dxPatchChanged = true;
		}
		break;
	}
	case DKind::DX_OP:
		if (dx != nullptr && dx->opSwitch(c.param) != (pos != 0)) {
			dx->setOpSwitch(c.param, pos != 0);
			sound->sources[0].dxPatchChanged = true;
		}
		break;
	case DKind::UK_PRESET: {
		// As the ULTRAKIK preset menu
		const int32_t choice = std::min<int32_t>(pos, c.max);
		ds::RowSetup row = ds::rowSetupForUltrakik(choice);
		if (currentKitClip() == nullptr) {
			row.transpose = 0; // A synth plays it at the note
		}
		panelRowSetup(modelStack, sound, params, row);
		patch().setUltrakikPreset(choice);
		panelSetControls(modelStack, ds::ultrakikControlsFor(choice));
		sound->setDrumSynthKnobs(ds::Engine::ULTRAKIK);
		view.setKnobIndicatorLevels();
		ukPresetShown = choice;
		break;
	}
	case DKind::XIA_VARIANT: {
		// As SYNTH MODE moving to another variant: that variant's own preset
		const auto engine = patch().engine();
		const int32_t variant = std::min<int32_t>(pos, c.max);
		if (!ds::isXia(engine) || variant == patch().get(DP::XIA_VARIANT)) {
			break;
		}
		const ds::RowSetup row = ds::rowSetupForEngine(engine, variant);
		panelRowSetup(modelStack, sound, params, row);
		patch().setXiaPreset(engine, variant);
		patch().set(DP::SNAPPY_DECAY, ds::snappyByDefault(engine) ? 1 : 0);
		panelSetControls(modelStack, ds::controlsFromPatch(patch()));
		if (row.engineDecay >= 0) {
			setPatched(modelStack, ds::kDrumControlParams[DC::COMMON_DECAY], DC::fromValue(row.engineDecay));
		}
		sound->setDrumSynthKnobs(engine);
		view.setKnobIndicatorLevels();
		break;
	}
	case DKind::RINGS_MODEL:
	case DKind::RINGS_POLY: {
		const auto param = c.kind == DKind::RINGS_MODEL ? DP::RINGS_MODEL : DP::RINGS_POLY;
		const int32_t value = std::min<int32_t>(pos, c.max);
		if (patch().get(param) != value) {
			sound->killAllVoices(); // As its menus do
			patch().set(param, value);
			panelRingsVoiceLimit(sound);
		}
		break;
	}
	case DKind::MASTER_TRANSPOSE: {
		const int32_t transpose = transposeFromPanel(pos);
		if (sound->transpose != transpose) {
			sound->transpose = transpose;
			sound->recalculateAllVoicePhaseIncrements(flags());
		}
		break;
	}
	case DKind::POLY: {
		// CHOKE only in a kit
		const int32_t top = currentKitClip() != nullptr ? c.max : std::min<int32_t>(c.max, 3);
		sound->polyphonic = static_cast<PolyphonyMode>(std::min<int32_t>(pos, top));
		break;
	}
	case DKind::PRIORITY:
		sound->voicePriority = static_cast<VoicePriority>(std::min<int32_t>(pos, c.max));
		break;
	case DKind::FILTER_ROUTE:
		sound->filterRoute = static_cast<FilterRoute>(std::min<int32_t>(pos, c.max));
		break;
	case DKind::LFO_SYNC: {
		const int32_t option = std::min<int32_t>(pos, NUM_SYNC_VALUES - 1);
		LFOConfig& lfo = sound->lfoConfig[c.param];
		if (syncOption(lfo.syncType, lfo.syncLevel) != option) {
			lfo.syncType = syncValueToSyncType(option);
			lfo.syncLevel = syncValueToSyncLevel(option);
			sound->resyncGlobalLFOs(); // As the LFO sync menu
			sound->setupPatchingForAllParamManagers(currentSong);
		}
		break;
	}
	case DKind::DELAY_SYNC: {
		const int32_t option = std::min<int32_t>(pos, NUM_SYNC_VALUES - 1);
		sound->delay.syncType = syncValueToSyncType(option);
		sound->delay.syncLevel = syncValueToSyncLevel(option);
		break;
	}
	case DKind::DELAY_PINGPONG:
		sound->delay.pingPong = pos != 0;
		break;
	case DKind::DELAY_ANALOG:
		sound->delay.analog = pos != 0;
		break;
	case DKind::CRUSH_TYPE:
		sound->crushType = static_cast<deluge::dsp::CrushType>(std::min<int32_t>(pos, c.max));
		break;
	case DKind::SAT_TYPE:
		sound->saturation.type = static_cast<deluge::dsp::SaturationType>(std::min<int32_t>(pos, c.max));
		break;
	case DKind::CLIP_TYPE:
		currentSong->masterClip.type = static_cast<deluge::dsp::MasterClipType>(std::min<int32_t>(pos, c.max));
		break;
	case DKind::CLIP_DRIVE:
		currentSong->masterClip.driveDb = std::min<int32_t>(pos, deluge::dsp::MasterClip::kMaxDriveDb);
		break;
	case DKind::CLIP_CEIL:
		currentSong->masterClip.ceilingDb =
		    std::min<int32_t>(pos, -deluge::dsp::MasterClip::kMinCeilingDb) + deluge::dsp::MasterClip::kMinCeilingDb;
		break;
	case DKind::SIDECHAIN_SEND: {
		const int32_t v = stepsFromPanel(pos, 50);
		sound->sideChainSendLevel = v == 50 ? 2147483647 : v * 42949673; // As its menu
		break;
	}
	case DKind::REVERB: {
		const float f = static_cast<float>(stepsFromPanel(pos, 50)) / 50;
		if (c.param == 0) {
			AudioEngine::reverb.setRoomSize(f);
		}
		else if (c.param == 1) {
			AudioEngine::reverb.setDamping(f);
		}
		else if (c.param == 2) {
			AudioEngine::reverb.setWidth(f);
		}
		else if (c.param == 3) {
			AudioEngine::reverb.setHPF(f);
		}
		else {
			AudioEngine::reverb.setLPF(f);
		}
		break;
	}
	case DKind::REVERB_MODEL: {
		// As REVERB > MODEL: a massive model takes its memory here, the old one gives its back
		const auto model = static_cast<deluge::dsp::Reverb::Model>(std::min<int32_t>(pos, c.max));
		if (model != AudioEngine::reverb.getModel()) {
			AudioEngine::reverb.setModel(model);
		}
		break;
	}
	case DKind::REVERB_EXTRA: {
		auto e = AudioEngine::reverb.getMassiveExtra();
		e.*massiveField(c.param) = static_cast<float>(stepsFromPanel(pos, 50)) / 50;
		AudioEngine::reverb.setMassiveExtra(e);
		break;
	}
	case DKind::STUTTER_MODE:
		stutterConfigOf(sound).mode = static_cast<StutterMode>(std::min<int32_t>(pos, c.max));
		break;
	case DKind::STUTTER_VARIATION:
		stutterConfigOf(sound).variation = static_cast<uint8_t>(std::min<int32_t>(pos, c.max));
		break;
	case DKind::STUTTER_MIX:
		stutterConfigOf(sound).mix = static_cast<uint8_t>(stepsFromPanel(pos, 50));
		break;
	case DKind::STUTTER_QUANTIZE:
		stutterConfigOf(sound).quantized = pos != 0;
		break;
	case DKind::COMP_MODE:
		sound->compressor.setMode(static_cast<deluge::dsp::CompMode>(std::min<int32_t>(pos, c.max)));
		break;
	case DKind::COMP_VALUE: {
		// As the compressor's menus: blend reaches full wet at the top, the rest stop a step short
		const int32_t v = stepsFromPanel(pos, kMaxKnobPos);
		RMSFeedbackCompressor& comp = sound->compressor;
		if (c.param == 3) {
			comp.setBlend(v >= kMaxKnobPos ? ONE_Q31 : lshiftAndSaturate<24>(v));
			break;
		}
		const q31_t knob = lshiftAndSaturate<24>(std::min<int32_t>(v, kMaxKnobPos - 1));
		if (c.param == 0) {
			comp.setRatio(knob);
		}
		else if (c.param == 1) {
			comp.setAttack(knob);
		}
		else if (c.param == 2) {
			comp.setRelease(knob);
		}
		else {
			comp.setSidechain(knob);
		}
		break;
	}
	case DKind::STUTTER_DIRECTION: {
		// As STUTTER > DIRECTION: following the song again takes the song's settings
		StutterConfig& st = sound->stutterConfig;
		const int32_t d = std::min<int32_t>(pos, c.max);
		st.useSongStutter = d == 0;
		st.reversed = d == 2 || d == 4;
		st.pingPong = d == 3 || d == 4;
		if (st.useSongStutter) {
			const StutterConfig& song = currentSong->globalEffectable.stutterConfig;
			st.quantized = song.quantized;
			st.reversed = song.reversed;
			st.pingPong = song.pingPong;
			st.mode = song.mode;
			st.variation = song.variation;
			st.mix = song.mix;
		}
		break;
	}
	case DKind::UNISON_SPREAD:
		sound->setUnisonStereoSpread(stepsFromPanel(pos, 50));
		break;
	case DKind::PAN_SPREAD:
		sound->voiceStereoSpread = static_cast<uint8_t>(stepsFromPanel(pos, kMaxVoiceStereoSpread));
		break;
	case DKind::BS_SETTING: {
		Source& source = sound->sources[c.param >> 2];
		switch (c.param & 3) {
		case 0:
			source.bsDensity = std::clamp<int32_t>(pos + 1, 1, deluge::dsp::Bribersaw::kMaxSaws);
			break;
		case 1:
			source.bsWidth = stepsFromPanel(pos, deluge::dsp::Bribersaw::kMaxWidth);
			break;
		case 2:
			source.bsSub = stepsFromPanel(pos, deluge::dsp::Bribersaw::kMaxSub);
			break;
		default:
			source.bsSubSquare = pos != 0;
			break;
		}
		break;
	}
	case DKind::BS_HALF:
		setPatched(modelStack, c.param, pos >= kPanelMax ? INT32_MAX : static_cast<int32_t>(pos) << 17);
		break;
	case DKind::BS_OSC2: {
		// As the osc type menu: the BRIBERSAW, or back to the Deluge's own square
		Source& source = sound->sources[1];
		const OscType to = pos != 0 ? OscType::BRIBERSAW : OscType::SQUARE;
		if (source.oscType == to) {
			break;
		}
		const OscType from = source.oscType;
		if (from > OscType::ANALOG_SAW_2 && from != OscType::BRIBERSAW) {
			sound->killAllVoices();
		}
		source.setOscType(to);
		if (from == OscType::SQUARE || to == OscType::SQUARE) {
			sound->setupPatchingForAllParamManagers(currentSong);
		}
		break;
	}
	case DKind::CHIP_SETTING: {
		Source& source = sound->sources[c.param >> 2];
		switch (c.param & 3) {
		case 0:
			source.chipModel = std::clamp<int32_t>(pos, 0, deluge::dsp::Chip::kNumModels - 1);
			break;
		case 1:
			source.chipMacro = std::clamp<int32_t>(pos, 0, deluge::dsp::Chip::kNumMacros - 1);
			break;
		case 2:
			source.chipSpeed = std::clamp<int32_t>(pos, 0, deluge::dsp::Chip::kMaxSpeed);
			break;
		default:
			source.chipVolSteps = pos != 0;
			break;
		}
		break;
	}
	case DKind::CHIP_OSC2: {
		// As the osc type menu: the CHIP, or back to the Deluge's own square
		Source& source = sound->sources[1];
		const OscType to = pos != 0 ? OscType::CHIP : OscType::SQUARE;
		if (source.oscType == to) {
			break;
		}
		const OscType from = source.oscType;
		if (from > OscType::ANALOG_SAW_2 && from != OscType::BRIBERSAW && from != OscType::CHIP) {
			sound->killAllVoices();
		}
		source.setOscType(to);
		if (from == OscType::SQUARE || to == OscType::SQUARE) {
			sound->setupPatchingForAllParamManagers(currentSong);
		}
		break;
	}
	}
}

void applyDrum(ModelStackWithThreeMainThings* modelStack, Sound* sound, ParamManagerForTimeline* params, uint8_t kind,
               int32_t id, int32_t pos) {
	applyControl(modelStack, sound, params, drumPanelControl(sound, kind, id), pos);
}

bool sendIfChanged(uint8_t const* header, uint8_t const* body, int32_t len, uint8_t* last, int32_t& lastLen, bool force,
                   int32_t space);

// ---- WAVE panel: the Deluge's own wavetable oscillators, as the tablet draws them (a 3D stack of the table's frames
// with each voice's place in it) and the settings that move through them. The same PANEL message (panel 3) and the
// tablet's 03 0F <id> <hi> <lo>. WTABLE (0x57) sends each loaded table's frames once, a chunk per panel poll; WTPOS
// (0x58) sends where the knob and every sounding voice are, while the panel shows.
enum class WKind : uint8_t {
	STANDARD,  ///< A patched param on the Deluge's standard 0-50 scale
	UNPATCHED, ///< An unpatched one
	CABLE_BI,  ///< A patch cable's amount, -max at the bottom, none in the middle, +max at the top
	TRANSPOSE, ///< An oscillator's transpose, -24 to +24 semitones (param: which oscillator)
};
struct WaveControl {
	WKind kind;
	int32_t param;
	PatchSource source = PatchSource::NONE;
};
constexpr int32_t kWavePosCableMax = 1 << 30; ///< A cable's 100%: the whole table
constexpr WaveControl kWave[kNumWavePanel] = {
    {WKind::STANDARD, P::LOCAL_OSC_A_WAVE_INDEX},                            // 0 osc A position
    {WKind::CABLE_BI, P::LOCAL_OSC_A_WAVE_INDEX, PatchSource::ENVELOPE_1},   // 1 envelope 2 to it
    {WKind::CABLE_BI, P::LOCAL_OSC_A_WAVE_INDEX, PatchSource::LFO_GLOBAL_1}, // 2 LFO 1 to it
    {WKind::STANDARD, P::LOCAL_OSC_A_VOLUME},                                // 3 osc A level
    {WKind::TRANSPOSE, 0},                                                   // 4 osc A transpose
    {WKind::STANDARD, P::LOCAL_OSC_B_WAVE_INDEX},                            // 5-9 the same for osc B
    {WKind::CABLE_BI, P::LOCAL_OSC_B_WAVE_INDEX, PatchSource::ENVELOPE_1},
    {WKind::CABLE_BI, P::LOCAL_OSC_B_WAVE_INDEX, PatchSource::LFO_GLOBAL_1},
    {WKind::STANDARD, P::LOCAL_OSC_B_VOLUME},
    {WKind::TRANSPOSE, 1},
    {WKind::STANDARD, P::GLOBAL_LFO_FREQ_1},  // 10 LFO 1 rate
    {WKind::STANDARD, P::LOCAL_ENV_1_ATTACK}, // 11-14 envelope 2, the one that sweeps the position
    {WKind::STANDARD, P::LOCAL_ENV_1_DECAY},
    {WKind::STANDARD, P::LOCAL_ENV_1_SUSTAIN},
    {WKind::STANDARD, P::LOCAL_ENV_1_RELEASE},
    {WKind::STANDARD, P::LOCAL_LPF_FREQ},      // 15 cutoff
    {WKind::STANDARD, P::LOCAL_LPF_RESONANCE}, // 16 resonance
    {WKind::STANDARD, P::LOCAL_ENV_0_ATTACK},  // 17-20 amp envelope
    {WKind::STANDARD, P::LOCAL_ENV_0_DECAY},
    {WKind::STANDARD, P::LOCAL_ENV_0_SUSTAIN},
    {WKind::STANDARD, P::LOCAL_ENV_0_RELEASE},
    {WKind::STANDARD, P::LOCAL_FOLD},            // 21 wavefolder
    {WKind::STANDARD, P::LOCAL_VOICE_FEEDBACK},  // 22 feedback
    {WKind::STANDARD, P::GLOBAL_VOLUME_POST_FX}, // 23 volume
    {WKind::STANDARD, P::GLOBAL_REVERB_AMOUNT},  // 24 reverb
};
static_assert(kNumWavePanel <= kMaxPanelControls && kNumWavePanel <= 64);
uint16_t pendingWave[kNumWavePanel];
uint64_t pendingWaveMask = 0;

/// The wavetable an oscillator plays, or null
WaveTable* waveTableOf(Sound* sound, int32_t s) {
	if (sound->getSynthMode() == SynthMode::FM) {
		return nullptr;
	}
	Source& source = sound->sources[s];
	if (source.oscType != OscType::WAVETABLE || source.ranges.getNumElements() == 0) {
		return nullptr;
	}
	AudioFile* file = source.ranges.getElement(0)->getAudioFileHolder()->audioFile;
	return (file != nullptr && file->type == AudioFileType::WAVETABLE) ? static_cast<WaveTable*>(file) : nullptr;
}

bool isWaveSound(Sound* sound) {
	return waveTableOf(sound, 0) != nullptr || waveTableOf(sound, 1) != nullptr;
}

int32_t panelFromBipolarAmount(int32_t amount, int32_t max) {
	const int64_t p = 8192 + static_cast<int64_t>(amount) * 8191 / max;
	return static_cast<int32_t>(std::clamp<int64_t>(p, 0, kPanelMax));
}
int32_t bipolarAmountFromPanel(int32_t pos, int32_t max) {
	if (pos >= 8190 && pos <= 8194) {
		return 0; // A detent round the middle, so the cable can be let go of
	}
	return static_cast<int32_t>(std::clamp<int64_t>((static_cast<int64_t>(pos) - 8192) * max / 8191, -max, max));
}

void readWavePanel(Sound* sound, ParamManagerForTimeline* params, int32_t* v) {
	PatchedParamSet* patched = params->getPatchedParamSet();
	UnpatchedParamSet* unpatched = params->getUnpatchedParamSet();
	PatchCableSet* cables = cablesOf(params);
	for (int32_t id = 0; id < kNumWavePanel; id++) {
		const WaveControl& c = kWave[id];
		int32_t pos = 0;
		switch (c.kind) {
		case WKind::STANDARD:
			pos = panelFromStandard(patched->getValue(c.param));
			break;
		case WKind::UNPATCHED:
			pos = unpatched != nullptr ? panelFromStandard(unpatchedShown(unpatched, patched, c.param)) : 0;
			break;
		case WKind::CABLE_BI:
			pos = panelFromBipolarAmount(cableAmount(cables, c.source, c.param), kWavePosCableMax);
			break;
		case WKind::TRANSPOSE:
			pos = ((std::clamp<int32_t>(sound->sources[c.param].transpose, -24, 24) + 24) * kPanelMax + 24) / 48;
			break;
		}
		v[id] = pos;
	}
}

void applyWave(ModelStackWithThreeMainThings* modelStack, Sound* sound, ParamManagerForTimeline* params, int32_t id,
               int32_t pos) {
	const WaveControl& c = kWave[id];
	pos = std::clamp<int32_t>(pos, 0, kPanelMax);
	switch (c.kind) {
	case WKind::STANDARD:
		setPatched(modelStack, c.param, standardFromPanel(pos));
		break;
	case WKind::UNPATCHED:
		setUnpatched(modelStack, c.param, standardFromPanel(pos));
		break;
	case WKind::CABLE_BI:
		setCable(modelStack, c.source, c.param, bipolarAmountFromPanel(pos, kWavePosCableMax));
		break;
	case WKind::TRANSPOSE: {
		Source& source = sound->sources[c.param];
		const int32_t transpose = (pos * 48 + kPanelMax / 2) / kPanelMax - 24;
		if (source.transpose != transpose) {
			source.transpose = transpose;
			char memory[MODEL_STACK_MAX_SIZE];
			sound->recalculateAllVoicePhaseIncrements(panelModelStack(memory, sound, params)->addSoundFlags());
		}
		break;
	}
	}
}

// WTABLE body: version, oscillator (0 A, 1 B), table id (changes with the table), total cycles (2 bytes), frames sent
// in all (0 = no table), points per frame (2 bytes), first frame in this chunk, frames in this chunk, name length,
// name, then each frame's points (one byte each, 64 = zero), frames evenly spread over the table's cycles.
constexpr uint8_t kWaveTableHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x57};
constexpr uint8_t kWavePosHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x58};
constexpr int32_t kWaveFrames = 64;
constexpr int32_t kWavePoints = 128;
constexpr int32_t kWaveChunkFrames = 8;
constexpr int32_t kWaveNameMax = 32;
constexpr int32_t kWaveTableDuplicates = 7; ///< wave_table.cpp's WAVETABLE_NUM_DUPLICATE_SAMPLES_AT_END_OF_CYCLE
struct WaveTableSend {
	WaveTable* table = nullptr; ///< The one being or last sent
	int32_t numCycles = 0;
	uint8_t id = 0;
	int32_t frames = 0; ///< To send in all
	int32_t next = -1;  ///< Next frame to send; frames = all sent, -1 = the "no table" message still to send
	int32_t peak = 1;   ///< The loudest point among the frames sent, so quiet tables fill the height
	char name[kWaveNameMax + 1] = {};
};
WaveTableSend waveSends[2];
void waveSendsForget() {
	for (auto& w : waveSends) {
		w.table = nullptr;
		w.numCycles = 0;
		w.frames = 0;
		w.next = -1; // A "no table" message first, so the tablet drops what it had
	}
}
uint8_t waveTableIds = 0;
uint8_t lastWavePos[1 + 2 * (1 + 2 + 1 + 2 * 8)]; ///< Version, then per oscillator: has, knob, count, 8 voices
int32_t lastWavePosLen = 0;

int32_t waveCycleOf(const WaveTableSend& w, int32_t frame) {
	return (w.frames <= 1) ? 0 : (frame * (w.numCycles - 1) + (w.frames - 1) / 2) / (w.frames - 1);
}

/// A point of a cycle, from the band holding it with the most samples per cycle
int32_t wavePoint(WaveTable* table, int32_t cycle, int32_t point) {
	for (int32_t b = 0; b < table->bands.getNumElements(); b++) {
		auto* band = static_cast<WaveTableBand*>(table->bands.getElementAddress(b));
		if (band->dataAccessAddress == nullptr || cycle < band->fromCycleNumber || cycle >= band->toCycleNumber) {
			continue;
		}
		const int32_t size = band->cycleSizeNoDuplicates;
		return band->dataAccessAddress[cycle * (size + kWaveTableDuplicates) + point * size / kWavePoints];
	}
	return 0;
}

/// Start sending an oscillator's table again if it isn't the one sent (or force)
void waveTableCheck(Sound* sound, int32_t s, bool force) {
	WaveTableSend& w = waveSends[s];
	WaveTable* table = sound != nullptr ? waveTableOf(sound, s) : nullptr;
	const int32_t numCycles = table != nullptr ? table->numCycles : 0;
	if (!force && table == w.table && numCycles == w.numCycles) {
		return;
	}
	w.table = table;
	w.numCycles = numCycles;
	w.id = waveTableIds = (waveTableIds + 1) & 0x7F;
	w.name[0] = 0;
	if (table == nullptr || numCycles < 1) {
		w.frames = 0;
		w.next = -1;
		return;
	}
	w.frames = std::min<int32_t>(kWaveFrames, numCycles);
	w.next = 0;
	// The file's name without its folders or extension
	const char* path = table->filePath.get();
	const char* slash = strrchr(path, '/');
	const char* start = slash != nullptr ? slash + 1 : path;
	int32_t n = 0;
	while (start[n] != 0 && start[n] != '.' && n < kWaveNameMax) {
		w.name[n] = start[n];
		n++;
	}
	w.name[n] = 0;
	int32_t peak = 1;
	for (int32_t f = 0; f < w.frames; f++) {
		const int32_t cycle = waveCycleOf(w, f);
		for (int32_t p = 0; p < kWavePoints; p++) {
			peak = std::max<int32_t>(peak, std::abs(wavePoint(table, cycle, p)));
		}
	}
	w.peak = peak;
}

/// Send the next chunk of whichever table still has some. Returns true if anything is left to send.
bool waveTableSendChunk() {
	for (int32_t s = 0; s < 2; s++) {
		WaveTableSend& w = waveSends[s];
		if (w.next >= w.frames && w.frames != 0) {
			continue;
		}
		if (w.frames == 0 && w.next != -1) {
			continue;
		}
		if (w.table == nullptr && w.frames != 0) {
			continue; // Can't be, but never read through a null table
		}
		PLACE_SDRAM_BSS static uint8_t body[13 + kWaveNameMax + kWaveChunkFrames * kWavePoints];
		const int32_t first = std::max<int32_t>(w.next, 0);
		const int32_t count = std::min<int32_t>(kWaveChunkFrames, w.frames - first);
		int32_t i = 0;
		body[i++] = kStateVersion;
		body[i++] = s;
		body[i++] = w.id;
		const int32_t cycles = std::min<int32_t>(w.numCycles, 16383);
		body[i++] = (cycles >> 7) & 0x7F;
		body[i++] = cycles & 0x7F;
		body[i++] = w.frames;
		body[i++] = (kWavePoints >> 7) & 0x7F; // 128 doesn't fit in a SysEx data byte
		body[i++] = kWavePoints & 0x7F;
		body[i++] = first;
		body[i++] = std::max<int32_t>(count, 0);
		const int32_t nameLen = strlen(w.name);
		body[i++] = nameLen;
		for (int32_t c = 0; c < nameLen; c++) {
			body[i++] = w.name[c] & 0x7F;
		}
		for (int32_t f = first; f < first + count; f++) {
			const int32_t cycle = waveCycleOf(w, f);
			for (int32_t p = 0; p < kWavePoints; p++) {
				const int32_t v = 64 + wavePoint(w.table, cycle, p) * 63 / w.peak;
				body[i++] = std::clamp<int32_t>(v, 0, 127);
			}
		}
		if (!sendFramed(*midiStateCable, kWaveTableHeader, false, body, i)) {
			return true; // No room: next poll
		}
		w.next = (w.frames == 0) ? 0 : first + count;
		return true;
	}
	return false;
}

/// WTPOS body: version, then for each oscillator: has a table, its knob's place (2 bytes, 14-bit through the table),
/// voice count, each sounding voice's place (2 bytes). Places include everything patched to them.
int32_t buildWavePos(Sound* sound, ParamManagerForTimeline* params, uint8_t* out) {
	int32_t i = 0;
	out[i++] = kStateVersion;
	for (int32_t s = 0; s < 2; s++) {
		const bool has = waveTableOf(sound, s) != nullptr;
		out[i++] = has;
		const int32_t knob = params->getPatchedParamSet()->getValue(P::LOCAL_OSC_A_WAVE_INDEX + s);
		const int32_t base = static_cast<int32_t>((static_cast<int64_t>(knob) + 2147483648LL) >> 18);
		out[i++] = (base >> 7) & 0x7F;
		out[i++] = base & 0x7F;
		const int32_t countAt = i++;
		int32_t n = 0;
		if (has) {
			for (const auto& voice : sound->voices()) {
				if (n >= 8) {
					break;
				}
				// The oscillator reads paramFinalValues + 2^30 as a 31-bit place through the table
				const int64_t place =
				    static_cast<int64_t>(voice->paramFinalValues[P::LOCAL_OSC_A_WAVE_INDEX + s]) + 1073741824LL;
				const int32_t pos = static_cast<int32_t>(std::clamp<int64_t>(place >> 17, 0, kPanelMax));
				out[i++] = (pos >> 7) & 0x7F;
				out[i++] = pos & 0x7F;
				n++;
			}
		}
		out[countAt] = n;
	}
	return i;
}

/// The wave panel's extras, from the panel poll: positions when they move, and the tables a chunk at a time
void sendWaveExtras(bool force) {
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	if (!currentSoundAndParams(sound, params) || params->getPatchedParamSet() == nullptr || !isWaveSound(sound)) {
		return;
	}
	if (force) {
		lastWavePosLen = 0;
	}
	waveTableCheck(sound, 0, force);
	waveTableCheck(sound, 1, force);
	uint8_t pos[sizeof(lastWavePos)];
	const int32_t posLen = buildWavePos(sound, params, pos);
	sendIfChanged(kWavePosHeader, pos, posLen, lastWavePos, lastWavePosLen, false, 0);
	if (midiStateCable->sendBufferSpace() >= 1300) {
		waveTableSendChunk();
	}
}

/// Apply the tablet's waiting moves to the sound being played, if it's still the engine they were for
void runPendingPanel() {
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	// Not while a browser is open: loading a preset swaps the sound over several steps
	if (browserIsOpen() || !currentSoundAndParams(sound, params) || params->getPatchedParamSet() == nullptr) {
		pendingPanelMask = pendingBrophetMask = pendingWaveMask = pendingDrumMask = 0;
		return;
	}
	const bool bruno = isBrunoSound(sound);
	const bool brophet = isBrophetSound(sound);
	const uint8_t drumKind = drumPanelKind(sound);
	const bool wave = !bruno && !brophet && drumKind == 0 && isWaveSound(sound);
	if (drumKind == 0 || drumKind != pendingDrumKind) {
		pendingDrumMask = 0; // Moves made on another engine's panel
	}
	if (!bruno) {
		pendingPanelMask = 0; // Moves for a panel that isn't this sound's
	}
	if (!brophet) {
		pendingBrophetMask = 0;
	}
	if (!wave) {
		pendingWaveMask = 0;
	}
	if (pendingPanelMask == 0 && pendingBrophetMask == 0 && pendingWaveMask == 0 && pendingDrumMask == 0) {
		return;
	}
	notePanelKind(bruno ? 1 : brophet ? 2 : drumKind != 0 ? drumKind : 3);
	panelFlagsFor(sound);
	char memory[MODEL_STACK_MAX_SIZE];
	ModelStackWithThreeMainThings* modelStack = panelModelStack(memory, sound, params);
	bool any = false;
	for (int32_t c = 0; c < NUM_PANEL; c++) {
		if (!(pendingPanelMask & (uint64_t{1} << c))) {
			continue;
		}
		pendingPanelMask &= ~(uint64_t{1} << c);
		applyPanel(modelStack, sound, params, c, pendingPanel[c]);
		any = true;
	}
	for (int32_t c = 0; c < kNumBrophetPanel; c++) {
		if (!(pendingBrophetMask & (uint64_t{1} << c))) {
			continue;
		}
		pendingBrophetMask &= ~(uint64_t{1} << c);
		applyBrophet(modelStack, sound, params, c, pendingBrophet[c]);
		any = true;
	}
	for (int32_t c = 0; c < kNumWavePanel; c++) {
		if (!(pendingWaveMask & (uint64_t{1} << c))) {
			continue;
		}
		pendingWaveMask &= ~(uint64_t{1} << c);
		applyWave(modelStack, sound, params, c, pendingWave[c]);
		any = true;
	}
	for (int32_t c = 0; c < kMaxDrumPanel; c++) {
		if (!(pendingDrumMask & (uint64_t{1} << c))) {
			continue;
		}
		pendingDrumMask &= ~(uint64_t{1} << c);
		applyDrum(modelStack, sound, params, drumKind, c, pendingDrum[c]);
		any = true;
	}
	if (any) {
		static_cast<Instrument*>(glassClip()->output)->beenEdited();
		// The gold knob lights and an open menu follow, as they do for automation
		view.notifyParamAutomationOccurred(params);
		uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 10); // Answer soon with where everything landed
	}
}

// ---- SOUND (0x5B): every setting of the sound being played (a synth, or the kit's selected row), shown below the
// engine panels. One table, sections the tablet lays out; the same reads and writes as the table built panels. The
// tablet moves one with 03 1B <id> <hi> <lo>; 03 1C <which> opens a setting on the Deluge (0 SYNTH MODE, 1 and 2 the
// oscillators' types), and 03 1D <option> <leave> picks an option of the open setting (and leaves the menu if 1).
enum SoundSec : uint8_t {
	S_OSC1,
	S_OSC2,
	S_OSCMIX,
	S_FMMOD,
	S_LPF,
	S_HPF,
	S_ROUTE,
	S_ENV,
	S_LFO,
	S_VOICE,
	S_PANSPREAD,
	S_FX,
	S_MASTER,
	S_REVCUT,    ///< The reverb's HPF and LPF: the models that have them
	S_MASSIVE,   ///< A massive reverb's own controls
	S_STUTMICRO, ///< The micro-loop stutter modes' variation and mix
};
struct SoundControl {
	DrumPanelControl c;
	SoundSec sec;
	uint8_t osc = 0; ///< 1: an oscillator's PW, 2: its wave position, 3: an FM carrier's feedback, 4: its type
};
#define SOUND_ENV(e)                                                                                                   \
	{{DKind::STANDARD, P::LOCAL_ENV_##e##_ATTACK}, S_ENV}, {{DKind::STANDARD, P::LOCAL_ENV_##e##_DECAY}, S_ENV},       \
	    {{DKind::STANDARD, P::LOCAL_ENV_##e##_SUSTAIN}, S_ENV}, {                                                      \
		{DKind::STANDARD, P::LOCAL_ENV_##e##_RELEASE}, S_ENV                                                           \
	}
PLACE_SDRAM_RODATA constexpr SoundControl kSoundTable[] = {
    // 0 OSC 1: type, level, transpose, PW, wave position, carrier feedback
    {{DKind::OSC_TYPE, 0, util::to_underlying(OscType::INPUT_STEREO)}, S_OSC1, 4},
    {{DKind::STANDARD, P::LOCAL_OSC_A_VOLUME}, S_OSC1},
    {{DKind::TRANSPOSE, 0}, S_OSC1},
    {{DKind::STANDARD, P::LOCAL_OSC_A_PHASE_WIDTH}, S_OSC1, 1},
    {{DKind::STANDARD, P::LOCAL_OSC_A_WAVE_INDEX}, S_OSC1, 2},
    {{DKind::STANDARD, P::LOCAL_CARRIER_0_FEEDBACK}, S_OSC1, 3},
    // 6 OSC 2
    {{DKind::OSC_TYPE, 1, util::to_underlying(OscType::INPUT_STEREO)}, S_OSC2, 4},
    {{DKind::STANDARD, P::LOCAL_OSC_B_VOLUME}, S_OSC2},
    {{DKind::TRANSPOSE, 1}, S_OSC2},
    {{DKind::STANDARD, P::LOCAL_OSC_B_PHASE_WIDTH}, S_OSC2, 1},
    {{DKind::STANDARD, P::LOCAL_OSC_B_WAVE_INDEX}, S_OSC2, 2},
    {{DKind::STANDARD, P::LOCAL_CARRIER_1_FEEDBACK}, S_OSC2, 3},
    // 12 sync, noise
    {{DKind::SYNC, 0, 1}, S_OSCMIX},
    {{DKind::STANDARD, P::LOCAL_NOISE_VOLUME}, S_OSCMIX},
    // 14 FM modulators
    {{DKind::STANDARD, P::LOCAL_MODULATOR_0_VOLUME}, S_FMMOD},
    {{DKind::MOD_TRANSPOSE, 0}, S_FMMOD},
    {{DKind::STANDARD, P::LOCAL_MODULATOR_0_FEEDBACK}, S_FMMOD},
    {{DKind::STANDARD, P::LOCAL_MODULATOR_1_VOLUME}, S_FMMOD},
    {{DKind::MOD_TRANSPOSE, 1}, S_FMMOD},
    {{DKind::STANDARD, P::LOCAL_MODULATOR_1_FEEDBACK}, S_FMMOD},
    {{DKind::MOD2_DEST, 0, 1}, S_FMMOD},
    // 21 LPF, 25 HPF, 29 route
    {{DKind::LPF_MODE, 0, kNumLPFModes}, S_LPF},
    {{DKind::STANDARD, P::LOCAL_LPF_FREQ}, S_LPF},
    {{DKind::STANDARD, P::LOCAL_LPF_RESONANCE}, S_LPF},
    {{DKind::STANDARD, P::LOCAL_LPF_MORPH}, S_LPF},
    {{DKind::HPF_MODE, 0, 3}, S_HPF},
    {{DKind::STANDARD, P::LOCAL_HPF_FREQ}, S_HPF},
    {{DKind::STANDARD, P::LOCAL_HPF_RESONANCE}, S_HPF},
    {{DKind::STANDARD, P::LOCAL_HPF_MORPH}, S_HPF},
    {{DKind::FILTER_ROUTE, 0, 2}, S_ROUTE},
    // 30 ENV 1 to 4 (attack, decay, sustain, release)
    SOUND_ENV(0),
    SOUND_ENV(1),
    SOUND_ENV(2),
    SOUND_ENV(3),
    // 46 LFO 1 to 4 (shape, rate, sync)
    {{DKind::LFO_TYPE, LFO1_ID, 6}, S_LFO},
    {{DKind::STANDARD, P::GLOBAL_LFO_FREQ_1}, S_LFO},
    {{DKind::LFO_SYNC, LFO1_ID, NUM_SYNC_VALUES - 1}, S_LFO},
    {{DKind::LFO_TYPE, LFO2_ID, 6}, S_LFO},
    {{DKind::STANDARD, P::LOCAL_LFO_LOCAL_FREQ_1}, S_LFO},
    {{DKind::LFO_SYNC, LFO2_ID, NUM_SYNC_VALUES - 1}, S_LFO},
    {{DKind::LFO_TYPE, LFO3_ID, 6}, S_LFO},
    {{DKind::STANDARD, P::GLOBAL_LFO_FREQ_2}, S_LFO},
    {{DKind::LFO_SYNC, LFO3_ID, NUM_SYNC_VALUES - 1}, S_LFO},
    {{DKind::LFO_TYPE, LFO4_ID, 6}, S_LFO},
    {{DKind::STANDARD, P::LOCAL_LFO_LOCAL_FREQ_2}, S_LFO},
    {{DKind::LFO_SYNC, LFO4_ID, NUM_SYNC_VALUES - 1}, S_LFO},
    // 58 voice: polyphony, unison voices, detune, spread, portamento, priority, transpose, pan, level, pan spread,
    // wavefold, voice feedback
    {{DKind::POLY, 0, 4}, S_VOICE},
    {{DKind::UNISON_NUM, 0, 7}, S_VOICE},
    {{DKind::UNISON_DETUNE}, S_VOICE},
    {{DKind::UNISON_SPREAD}, S_VOICE},
    {{DKind::UNPATCHED, P::UNPATCHED_PORTAMENTO}, S_VOICE},
    {{DKind::PRIORITY, 0, 2}, S_VOICE},
    {{DKind::MASTER_TRANSPOSE}, S_VOICE},
    {{DKind::STANDARD, P::LOCAL_PAN}, S_VOICE},
    {{DKind::STANDARD, P::GLOBAL_VOLUME_POST_FX}, S_VOICE},
    {{DKind::PAN_SPREAD}, S_PANSPREAD},
    {{DKind::STANDARD, P::LOCAL_FOLD}, S_VOICE},
    {{DKind::STANDARD, P::LOCAL_VOICE_FEEDBACK}, S_VOICE},
    // 70 mod FX: type, rate, depth, feedback, offset
    {{DKind::MODFX_TYPE, 0, kNumModFXTypes - 1}, S_FX},
    {{DKind::STANDARD, P::GLOBAL_MOD_FX_RATE}, S_FX},
    {{DKind::STANDARD, P::GLOBAL_MOD_FX_DEPTH}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_MOD_FX_FEEDBACK}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_MOD_FX_OFFSET}, S_FX},
    // 75 delay: amount, rate, feedback, tone, sync, ping pong, analog
    {{DKind::STANDARD, P::GLOBAL_DELAY_FEEDBACK}, S_FX},
    {{DKind::STANDARD, P::GLOBAL_DELAY_RATE}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_DELAY_FEEDBACK}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_DELAY_TONE}, S_FX},
    {{DKind::DELAY_SYNC, 0, NUM_SYNC_VALUES - 1}, S_FX},
    {{DKind::DELAY_PINGPONG, 0, 1}, S_FX},
    {{DKind::DELAY_ANALOG, 0, 1}, S_FX},
    // 82 reverb: amount, then the song's room size, damping, width
    {{DKind::STANDARD, P::GLOBAL_REVERB_AMOUNT}, S_FX},
    {{DKind::REVERB, 0}, S_FX},
    {{DKind::REVERB, 1}, S_FX},
    {{DKind::REVERB, 2}, S_FX},
    // 86 EQ: bass, treble, bass freq, treble freq
    {{DKind::UNPATCHED, P::UNPATCHED_BASS}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_TREBLE}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_BASS_FREQ}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_TREBLE_FREQ}, S_FX},
    // 90 distortion: saturation type and drive, crush type, bitcrush, decimation
    {{DKind::SAT_TYPE, 0, util::to_underlying(deluge::dsp::SaturationType::NUM_TYPES) - 1}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_SATURATION}, S_FX},
    {{DKind::CRUSH_TYPE, 0, util::to_underlying(deluge::dsp::CrushType::NUM_TYPES) - 1}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_BITCRUSHING}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_SAMPLE_RATE_REDUCTION}, S_FX},
    // 95 sidechain: send, ducking, shape, compressor threshold
    {{DKind::SIDECHAIN_SEND}, S_FX},
    {{DKind::STANDARD, P::GLOBAL_VOLUME_POST_REVERB_SEND}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_SIDECHAIN_SHAPE}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_COMPRESSOR_THRESHOLD}, S_FX},
    // 99 arp rate and gate, stutter rate
    {{DKind::STANDARD, P::GLOBAL_ARP_RATE}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_ARP_GATE}, S_FX},
    {{DKind::UNPATCHED, P::UNPATCHED_STUTTER_RATE}, S_FX},
    // 102 the song's master clip: type, drive, ceiling
    {{DKind::CLIP_TYPE, 0, deluge::dsp::kNumMasterClipTypes - 1}, S_MASTER},
    {{DKind::CLIP_DRIVE, 0, deluge::dsp::MasterClip::kMaxDriveDb}, S_MASTER},
    {{DKind::CLIP_CEIL, 0, -deluge::dsp::MasterClip::kMinCeilingDb}, S_MASTER},
    // 105 the song's reverb model, its HPF and LPF, then VOID's feedback, warp, density, mod rate, mod depth (its ROOM
    // SIZE is its time)
    {{DKind::REVERB_MODEL, 0, util::to_underlying(deluge::dsp::Reverb::Model::NUM_MODELS) - 1}, S_FX},
    {{DKind::REVERB, 3}, S_REVCUT},
    {{DKind::REVERB, 4}, S_REVCUT},
    {{DKind::REVERB_EXTRA, 0}, S_MASSIVE},
    {{DKind::REVERB_EXTRA, 1}, S_MASSIVE},
    {{DKind::REVERB_EXTRA, 2}, S_MASSIVE},
    {{DKind::REVERB_EXTRA, 3}, S_MASSIVE},
    {{DKind::REVERB_EXTRA, 4}, S_MASSIVE},
    // 113 stutter mode, variation, mix, direction, quantize
    {{DKind::STUTTER_MODE, 0, util::to_underlying(StutterMode::NUM_MODES) - 1}, S_FX},
    {{DKind::STUTTER_VARIATION, 0, 3}, S_STUTMICRO},
    {{DKind::STUTTER_MIX}, S_STUTMICRO},
    {{DKind::STUTTER_DIRECTION, 0, 4}, S_FX},
    {{DKind::STUTTER_QUANTIZE, 0, 1}, S_FX},
    // 118 compressor: mode, then ratio, attack, release, blend, HPF (its threshold is 98)
    {{DKind::COMP_MODE, 0, util::to_underlying(deluge::dsp::CompMode::NUM_MODES) - 1}, S_FX},
    {{DKind::COMP_VALUE, 0}, S_FX},
    {{DKind::COMP_VALUE, 1}, S_FX},
    {{DKind::COMP_VALUE, 2}, S_FX},
    {{DKind::COMP_VALUE, 3}, S_FX},
    {{DKind::COMP_VALUE, 4}, S_FX},
};
#undef SOUND_ENV
constexpr int32_t kNumSound = sizeof(kSoundTable) / sizeof(kSoundTable[0]);
static_assert(kNumSound <= 128);
constexpr int32_t kSoundMaskBytes = (kNumSound + 6) / 7;
constexpr int32_t kSoundTextMax = 12;
constexpr uint8_t kSoundHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x5B};
PLACE_SDRAM_BSS uint8_t lastSound[4 + kSoundMaskBytes + 2 * kNumSound + 1 + 8 * (2 + kSoundTextMax)];
int32_t lastSoundLen = 0;
uint16_t pendingSound[kNumSound];
uint64_t pendingSoundMask[2] = {0, 0};
int32_t pendingOpenSetting = -1; ///< 03 1C: the setting to open on the Deluge
int32_t pendingMenuPick = -1;    ///< 03 1D: the option to pick in the open setting
bool pendingMenuPickLeave = false;

/// Whether a SOUND control means anything for this sound: the oscillators only on the Deluge's own synth modes (an
/// engine panel has its own), FM's modulators only on FM, an oscillator's PW and wave position by its type
bool soundShows(Sound* sound, const SoundControl& s) {
	const Source& source0 = sound->sources[0];
	const SynthMode mode = sound->getSynthMode();
	const bool fm = mode == SynthMode::FM;
	const bool ownOscs =
	    source0.oscType != OscType::DRUM_SYNTH && source0.oscType != OscType::DX7 && mode != SynthMode::TB303;
	switch (s.sec) {
	case S_OSC1:
	case S_OSC2: {
		if (!ownOscs) {
			return false;
		}
		const OscType type = sound->sources[s.sec == S_OSC1 ? 0 : 1].oscType;
		switch (s.osc) {
		case 1: // PULSE WIDTH, BRIBERSAW's SHAPE, CHIP's DUTY
			return !fm && type != OscType::SINE
			       && (type <= OscType::ANALOG_SAW_2 || type == OscType::BRIBERSAW || type == OscType::CHIP);
		case 2: // WAVE INDEX, BRIBERSAW's DETUNE, CHIP's WAVE
			return !fm && (type == OscType::WAVETABLE || type == OscType::BRIBERSAW || type == OscType::CHIP);
		case 3: // FEEDBACK, BRIBERSAW's SHIFT, CHIP's SYNC
			return fm || type == OscType::BRIBERSAW || type == OscType::CHIP;
		case 4:
			return !fm;
		default:
			return true;
		}
	}
	case S_OSCMIX:
		return ownOscs && !fm;
	case S_FMMOD:
		return ownOscs && fm;
	case S_PANSPREAD:
		return sound->canSpreadVoices();
	case S_REVCUT: {
		const auto model = AudioEngine::reverb.getModel();
		return model == deluge::dsp::Reverb::Model::MUTABLE || model == deluge::dsp::Reverb::Model::DIGITAL
		       || deluge::dsp::Reverb::isMassive(model);
	}
	case S_MASSIVE:
		return deluge::dsp::Reverb::isMassive(AudioEngine::reverb.getModel());
	case S_STUTMICRO:
		return stutterConfigOf(sound).mode >= StutterMode::OCTAVES;
	default:
		return true;
	}
}

/// SOUND body: version, count, flags (1 a kit row), which controls this sound has (count bits, 7 a byte, control 0 in
/// bit 0 of the first), each control's position (2 bytes: 14-bit, a stepped one its choice), then texts: how many, and
/// each one's control and its text (the syncs' note lengths)
int32_t buildSound(uint8_t* out) {
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	int32_t i = 0;
	out[i++] = kStateVersion;
	if (!currentSoundAndParams(sound, params) || params->getPatchedParamSet() == nullptr) {
		out[i++] = 0;
		return i;
	}
	out[i++] = kNumSound;
	out[i++] = currentKitClip() != nullptr ? 1 : 0;
	const int32_t maskAt = i;
	memset(out + i, 0, kSoundMaskBytes);
	i += kSoundMaskBytes;
	for (int32_t id = 0; id < kNumSound; id++) {
		const SoundControl& s = kSoundTable[id];
		if (soundShows(sound, s)) {
			out[maskAt + id / 7] |= 1 << (id % 7);
		}
		const int32_t pos = std::clamp<int32_t>(readControl(sound, params, s.c), 0, kPanelMax);
		out[i++] = (pos >> 7) & 0x7F;
		out[i++] = pos & 0x7F;
	}
	const int32_t textCountAt = i++;
	int32_t texts = 0;
	for (int32_t id = 0; id < kNumSound && texts < 8; id++) {
		const SoundControl& s = kSoundTable[id];
		if (s.c.kind != DKind::LFO_SYNC && s.c.kind != DKind::DELAY_SYNC) {
			continue;
		}
		const int32_t option = readControl(sound, params, s.c);
		DEF_STACK_STRING_BUF(buffer, 30);
		if (option == 0) {
			buffer.append("OFF");
		}
		else {
			syncValueToString(option, buffer, currentSong->getInputTickMagnitude());
		}
		out[i++] = id;
		const int32_t n = std::min<int32_t>(buffer.size(), kSoundTextMax);
		out[i++] = n;
		for (int32_t c = 0; c < n; c++) {
			const char ch = buffer.data()[c];
			out[i++] = (ch >= 0x20 && ch <= 0x7E) ? ch : '?';
		}
		texts++;
	}
	out[textCountAt] = texts;
	return i;
}

/// The tablet's SOUND moves, on the sound being played
void runPendingSound() {
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	if (browserIsOpen() || !currentSoundAndParams(sound, params) || params->getPatchedParamSet() == nullptr) {
		pendingSoundMask[0] = pendingSoundMask[1] = 0;
		return;
	}
	char memory[MODEL_STACK_MAX_SIZE];
	ModelStackWithThreeMainThings* modelStack = panelModelStack(memory, sound, params);
	bool any = false;
	for (int32_t id = 0; id < kNumSound; id++) {
		uint64_t& mask = pendingSoundMask[id / 64];
		const uint64_t bit = uint64_t{1} << (id % 64);
		if (!(mask & bit)) {
			continue;
		}
		mask &= ~bit;
		if (!soundShows(sound, kSoundTable[id])) {
			continue; // Not this sound's (the track changed under the finger)
		}
		applyControl(modelStack, sound, params, kSoundTable[id].c, pendingSound[id]);
		any = true;
	}
	if (any) {
		static_cast<Instrument*>(glassClip()->output)->beenEdited();
		view.notifyParamAutomationOccurred(params);
		uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 10);
	}
}

/// True where SHIFT + a shortcut pad goes to the sound editor on the Deluge itself: the clip views, the keyboard,
/// performance view, the waveform marker editor and the sound editor
bool shortcutPadsReachSoundEditor() {
	UI* const ui = getCurrentUI();
	return ui == &soundEditor || ui == &instrumentClipView || ui == &automationView || ui == &audioClipView
	       || ui == &keyboardScreen || ui == &performanceView || ui == &sampleMarkerEditor;
}

/// Open a setting on the Deluge, as its shortcut would: the sound editor on it, for the sound being played
void runPendingOpenSetting() {
	const int32_t which = pendingOpenSetting;
	pendingOpenSetting = -1;
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	if (browserIsOpen() || !currentSoundAndParams(sound, params) || getRootUI() == nullptr || !glassIsHardware()) {
		return; // Locked on another sound: the setting would open for the hardware's
	}
	int32_t source = 0;
	MenuItem* item = companionSettingItem(which, source);
	if (item == nullptr || !item->isRelevant(sound, source)) {
		return;
	}
	if (getCurrentUI() != getRootUI()) {
		getCurrentUI()->close(); // Leave whatever is open, so the setting opens fresh
	}
	// In a kit Glass shows the selected row, whatever AFFECT ENTIRE says
	if (getCurrentUI() == getRootUI()
	    && soundEditor.setup(getCurrentClip(), item, source, SoundEditor::KitTarget::DRUM)) {
		openUI(&soundEditor);
	}
}

// ---- Transport, song (session clips and outputs), arranger ----
uint8_t lastTransport[12];
int32_t lastTransportLen = 0;
constexpr int32_t kMaxOutputs = 48;
int32_t put14(uint8_t* out, uint32_t v);
bool mixerOn = false; ///< Glass's mixer page is open
uint32_t mixerUntil = 0;
constexpr int32_t kMaxClips = 64;
constexpr int32_t kSongNameMax = 12;
constexpr int32_t kMaxInstances = 64;
PLACE_SDRAM_BSS uint8_t songBody[4 + kMaxClips * (12 + kSongNameMax)];
int32_t songBodyLen = 0;
PLACE_SDRAM_BSS uint8_t lastOutputs[4 + kMaxOutputs * (6 + kSongNameMax)];
constexpr uint8_t kUsbHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x5C};
uint8_t lastUsb[8 + kMaxOutputs * 2];
int32_t lastUsbLen = 0;
int32_t lastOutputsLen = 0;
PLACE_SDRAM_BSS uint8_t lastClips[sizeof(songBody)];
int32_t lastClipsLen = 0;
PLACE_SDRAM_BSS uint8_t lastArranger[16 + kMaxOutputs + kMaxInstances * 13];
uint8_t lastClipPos[4 + kMaxClips * 2];
int32_t lastClipPosLen = 0;
bool refreshPanels = false; ///< Keepalive: resend the picker, and any closed panel, in case one was missed
int32_t lastArrangerLen = 0;
int32_t lastArrangerPos = -2;

/// What the Deluge is showing, for the tablet: 0 other, 1 song rows, 2 song grid, 3 arranger, 4 instrument clip,
/// 5 audio clip, 6 keyboard, 7 automation, 8 performance
uint8_t viewCode() {
	UI* root = getRootUI();
	if (root == nullptr) {
		return 0;
	}
	switch (root->getUIType()) {
	case UIType::SESSION:
		return currentSong->sessionLayout == SessionLayoutType::SessionLayoutTypeGrid ? 2 : 1;
	case UIType::ARRANGER:
		return 3;
	case UIType::INSTRUMENT_CLIP:
		return 4;
	case UIType::AUDIO_CLIP:
		return 5;
	case UIType::KEYBOARD_SCREEN:
		return 6;
	case UIType::AUTOMATION:
		return 7;
	case UIType::PERFORMANCE:
		return 8;
	default:
		return 0;
	}
}

/// TRANSPORT body: version, flags (1 playing, 2 recording, 4 arrangement playing, 8 metronome, 16 recording to the
/// arrangement, 32 the tablet can leave a clip for song view and open clips from there, 64 it has the mixer), tempo
/// times 100 (3 bytes), view code
int32_t buildTransport(uint8_t* out) {
	int32_t i = 0;
	const bool playing = playbackHandler.isEitherClockActive();
	out[i++] = kStateVersion;
	out[i++] = (playing ? 1 : 0) | (playbackHandler.isCurrentlyRecording() ? 2 : 0)
	           | (playing && currentPlaybackMode == &arrangement ? 4 : 0) | (playbackHandler.metronomeOn ? 8 : 0)
	           | (playbackHandler.recording == RecordingMode::ARRANGEMENT ? 16 : 0)
	           | 32  // This firmware takes SONG (8 6) and open clip (31)
	           | 64; // and has the mixer (36 to 38)
	const int32_t bpm = std::clamp<int32_t>(
	    static_cast<int32_t>(playbackHandler.calculateBPMForDisplay() * 100.0f + 0.5f), 0, (1 << 21) - 1);
	out[i++] = (bpm >> 14) & 0x7F;
	out[i++] = (bpm >> 7) & 0x7F;
	out[i++] = bpm & 0x7F;
	out[i++] = viewCode();
	return i;
}

/// The colour a track's clips have on the pads. Grid view gives the track one; rows view colours each clip by its
/// notes, so there it's the row with the most of them (a clip with none: what its first or root note would be)
PLACE_SDRAM_TEXT RGB trackColour(Output* output) {
	if (currentSong->sessionLayout == SessionLayoutType::SessionLayoutTypeGrid && output->colour != 0) {
		return RGB::fromHue(output->colour);
	}
	Clip* clip = output->getActiveClip();
	if (clip == nullptr) {
		clip = currentSong->getClipWithOutput(output);
	}
	if (clip == nullptr) {
		return RGB::fromHue(output->colour);
	}
	if (clip->type == ClipType::AUDIO) {
		return static_cast<AudioClip*>(clip)->getColour();
	}
	auto* instrumentClip = static_cast<InstrumentClip*>(clip);
	const bool isKit = output->type == OutputType::KIT;
	int32_t y = isKit ? 0 : currentSong->key.rootNote;
	int8_t offset = 0;
	int32_t most = 0;
	for (int32_t r = 0; r < instrumentClip->noteRows.getNumElements(); r++) {
		NoteRow* row = instrumentClip->noteRows.getElement(r);
		const int32_t notes = row->notes.getNumElements();
		if (notes > most || (isKit && r == 0)) {
			most = notes;
			y = isKit ? r : row->y;
			offset = row->getColourOffset(instrumentClip);
		}
	}
	return instrumentClip->getMainColourFromY(y, offset);
}

/// A MIDI or CV track has no name of its own: its channel
PLACE_SDRAM_TEXT void channelName(Output* output, char* name, size_t size) {
	const int32_t channel = static_cast<NonAudioInstrument*>(output)->getChannel();
	if (output->type == OutputType::CV) {
		snprintf(name, size, channel < 2 ? "CV %d" : "CV 1+2", static_cast<int>(channel + 1));
	}
	else if (channel < 16) {
		const int32_t suffix = static_cast<MIDIInstrument*>(output)->channelSuffix;
		const char letter[2] = {suffix >= 0 && suffix < 26 ? static_cast<char>('A' + suffix) : '\0', '\0'};
		snprintf(name, size, "MIDI %d%s", static_cast<int>(channel + 1), letter);
	}
	else {
		snprintf(name, size, "%s", static_cast<MIDIInstrument*>(output)->sendsToMPE() ? "MIDI MPE" : "MIDI TRANSP");
	}
}

/// OUTPUTS body: version, count, index of the current one (127 none), then per output (arranger order, top first):
/// type, flags (1 muted in the arranger, 2 soloing in the arranger, 4 has a clip active), colour r g b (7 bits each),
/// name
PLACE_SDRAM_TEXT int32_t buildOutputs(uint8_t* out) {
	int32_t i = 0;
	out[i++] = kStateVersion;
	const int32_t countAt = i++;
	const int32_t currentAt = i++;
	out[currentAt] = 127;
	Output* current = getCurrentClip() != nullptr ? getCurrentClip()->output : nullptr;
	int32_t n = 0;
	for (Output* o = currentSong->firstOutput; o != nullptr && n < kMaxOutputs; o = o->next, n++) {
		if (o == current) {
			out[currentAt] = n;
		}
		out[i++] = static_cast<uint8_t>(o->type) & 0x7F;
		out[i++] = (o->mutedInArrangementMode ? 1 : 0) | (o->soloingInArrangementMode ? 2 : 0)
		           | (o->getActiveClip() != nullptr ? 4 : 0);
		const RGB rgb = trackColour(o);
		out[i++] = rgb.r >> 1;
		out[i++] = rgb.g >> 1;
		out[i++] = rgb.b >> 1;
		char name[kSongNameMax + 1];
		strncpy(name, o->name.get(), kSongNameMax);
		name[kSongNameMax] = 0;
		if (name[0] == 0 && (o->type == OutputType::MIDI_OUT || o->type == OutputType::CV)) {
			channelName(o, name, sizeof(name));
		}
		i += putName(out + i, name);
	}
	out[countAt] = n;
	return i;
}

/// Marks the USB body as the community firmware's multitrack layout (from v1.77). Where v1.55-v1.76 sent the mode
/// (0-2), so Glass can tell the two apart
constexpr uint8_t kUsbLayout = 0x40;

/// USB body: version, layout (kUsbLayout), mode in effect now (0 stereo, 1 off, 2 multitrack), the USB AUDIO setting
/// (same codes: takes effect at the next power-on), flags (1 the host is sending audio, 2 the host is collecting it,
/// 4 INPUT on), count, then per output (OUTPUTS order) its USB bus: 0 the main mix, 1-3 channels 3-4, 5-6, 7-8 in
/// place of the main mix (Output::getUSBBus(), only acted on in multitrack)
int32_t buildUsb(uint8_t* out) {
	int32_t i = 0;
	out[i++] = kStateVersion;
	out[i++] = kUsbLayout;
	out[i++] = deluge::usb_audio::multitrackActive() ? 2 : usbAudioActive() ? 0 : 1;
	out[i++] = std::min<uint8_t>(util::to_underlying(FlashStorage::usbAudioMode), 2);
	out[i++] = (deluge::usb_audio::receivingFromHost() ? 1 : 0) | (deluge::usb_audio::sendingToHost() ? 2 : 0)
	           | (deluge::usb_audio::directMonitoring ? 4 : 0);
	const int32_t countAt = i++;
	int32_t n = 0;
	for (Output* o = currentSong->firstOutput; o != nullptr && n < kMaxOutputs; o = o->next, n++) {
		out[i++] = o->getUSBBus();
	}
	out[countAt] = n;
	return i;
}

/// Where a clip has notes: 32 bits across its loop, bit n set if a note starts in that 32nd. Audio clips: all set.
uint32_t clipPattern(Clip* clip) {
	if (clip == nullptr) {
		return 0;
	}
	if (clip->type != ClipType::INSTRUMENT) {
		return 0xFFFFFFFF;
	}
	auto* instrumentClip = static_cast<InstrumentClip*>(clip);
	const int64_t length = std::max<int32_t>(clip->loopLength, 1);
	uint32_t bits = 0;
	int32_t looked = 0;
	for (int32_t r = 0; r < instrumentClip->noteRows.getNumElements() && bits != 0xFFFFFFFF; r++) {
		NoteRow* row = instrumentClip->noteRows.getElement(r);
		for (int32_t n = 0; n < row->notes.getNumElements() && looked < 2048; n++, looked++) {
			const int64_t bin = static_cast<int64_t>(row->notes.getElement(n)->pos) * 32 / length;
			if (bin >= 0 && bin < 32) {
				bits |= 1u << bin;
			}
		}
	}
	return bits;
}

/// 32 bits as 5 bytes of 7
int32_t putPattern(uint8_t* out, uint32_t bits) {
	for (int32_t b = 0; b < 5; b++) {
		out[b] = (bits >> (7 * b)) & 0x7F;
	}
	return 5;
}

/// CLIPS body: version, count, then per session clip (rows view order): output index, section (127 none), flags
/// (1 playing, 2 launch or stop pending, 4 audio, 8 soloing, 16 the current clip), note pattern (5 bytes, see
/// clipPattern), its section pad's colour (r g b, 7 bits each), name
int32_t buildClips(uint8_t* out) {
	int32_t i = 0;
	out[i++] = kStateVersion;
	const int32_t countAt = i++;
	const int32_t total = std::min<int32_t>(currentSong->sessionClips.getNumElements(), kMaxClips);
	Clip* current = getCurrentClip();
	for (int32_t c = 0; c < total; c++) {
		Clip* clip = currentSong->sessionClips.getClipAtIndex(c);
		const int32_t outputIndex = clip->output != nullptr ? currentSong->getOutputIndex(clip->output) : 127;
		out[i++] = static_cast<uint8_t>(std::clamp<int32_t>(outputIndex, 0, 127));
		out[i++] = clip->section < kMaxNumSections ? clip->section : 127;
		out[i++] = (currentSong->isClipActive(clip) ? 1 : 0) | (clip->armState != ArmState::OFF ? 2 : 0)
		           | (clip->type == ClipType::AUDIO ? 4 : 0) | (clip->soloingInSessionMode ? 8 : 0)
		           | (clip == current ? 16 : 0);
		i += putPattern(out + i, clipPattern(clip));
		const RGB section =
		    clip->section < kMaxNumSections ? RGB(defaultClipSectionColours[clip->section]) : RGB(0, 0, 0);
		out[i++] = section.r >> 1;
		out[i++] = section.g >> 1;
		out[i++] = section.b >> 1;
		char name[kSongNameMax + 1];
		strncpy(name, clip->name.get(), kSongNameMax);
		name[kSongNameMax] = 0;
		i += putName(out + i, name);
	}
	out[countAt] = total;
	return i;
}

/// CLIP_POS body: version, count, then per playing session clip its index and where it is in its loop (0 to 127)
int32_t buildClipPositions(uint8_t* out) {
	int32_t i = 0;
	out[i++] = kStateVersion;
	const int32_t countAt = i++;
	int32_t count = 0;
	if (playbackHandler.isEitherClockActive() && currentPlaybackMode != &arrangement) {
		const int32_t total = std::min<int32_t>(currentSong->sessionClips.getNumElements(), kMaxClips);
		for (int32_t c = 0; c < total; c++) {
			Clip* clip = currentSong->sessionClips.getClipAtIndex(c);
			if (!currentSong->isClipActive(clip) || clip->loopLength <= 0) {
				continue;
			}
			const int64_t pos = static_cast<int64_t>(clip->getLivePos()) % clip->loopLength;
			out[i++] = c;
			out[i++] = static_cast<uint8_t>(std::clamp<int64_t>(pos * 128 / clip->loopLength, 0, 127));
			count++;
		}
	}
	out[countAt] = count;
	return i;
}

/// The arranger window the pads show: its start and width in ticks
void arrangerWindow(int64_t& start, int64_t& width) {
	start = currentSong->xScroll[NAVIGATION_ARRANGEMENT];
	width = std::max<int64_t>(static_cast<int64_t>(currentSong->xZoom[NAVIGATION_ARRANGEMENT]) * kDisplayWidth, 1);
}

/// 14-bit fraction of the window, clamped to its edges
int32_t windowFraction(int64_t pos, int64_t start, int64_t width) {
	return static_cast<int32_t>(std::clamp<int64_t>((pos - start) * 16383 / width, 0, 16383));
}

void putTicks(uint8_t* out, int64_t ticks) {
	for (int32_t b = 3; b >= 0; b--) {
		*out++ = (std::max<int64_t>(ticks, 0) >> (7 * b)) & 0x7F;
	}
}

/// ARRANGER body: version, window start and width in ticks (4 bytes each, 7 bits a byte), arrangement length (4
/// bytes), then per output (as OUTPUTS) the number of its clip instances in the window and for each: start and end as
/// 14-bit fractions of the window, its clip's loop length as one too (at least 1), where the window cuts into its
/// loop (same units), and the clip's note pattern
int32_t buildArranger(uint8_t* out) {
	int32_t i = 0;
	out[i++] = kStateVersion;
	int64_t start;
	int64_t width;
	arrangerWindow(start, width);
	putTicks(out + i, start);
	i += 4;
	putTicks(out + i, width);
	i += 4;
	putTicks(out + i, arrangerView.getMaxLength());
	i += 4;
	int32_t instances = 0;
	int32_t n = 0;
	for (Output* o = currentSong->firstOutput; o != nullptr && n < kMaxOutputs; o = o->next, n++) {
		const int32_t countAt = i++;
		int32_t count = 0;
		for (int32_t k = 0; k < o->clipInstances.getNumElements() && instances < kMaxInstances; k++) {
			ClipInstance* instance = o->clipInstances.getElement(k);
			const int64_t a = instance->pos;
			const int64_t e = a + instance->length;
			if (e <= start || a >= start + width) {
				continue; // Not in the window
			}
			const int64_t loop =
			    std::max<int64_t>(instance->clip != nullptr ? instance->clip->loopLength : instance->length, 1);
			const int32_t values[4] = {windowFraction(a, start, width), windowFraction(e, start, width),
			                           static_cast<int32_t>(std::clamp<int64_t>(loop * 16383 / width, 1, 16383)),
			                           static_cast<int32_t>(std::clamp<int64_t>(
			                               std::max<int64_t>(start - a, 0) % loop * 16383 / width, 0, 16383))};
			for (int32_t v : values) {
				out[i++] = (v >> 7) & 0x7F;
				out[i++] = v & 0x7F;
			}
			i += putPattern(out + i, clipPattern(instance->clip));
			count++;
			instances++;
		}
		out[countAt] = count;
	}
	return i;
}

/// Where the beat is, 0-16383 over four quarter notes: from the playhead while playing, else at the song's tempo. The
/// same sum the section pads use (session_view.cpp beatPhase), so the tablet's glows run with them.
int32_t beatPhase4() {
	const uint64_t quarterNote = currentSong->getQuarterNoteLength();
	uint64_t position;
	uint64_t period;
	if (playbackHandler.isEitherClockActive()) {
		position = static_cast<uint64_t>(std::max<int64_t>(playbackHandler.getActualSwungTickCount(), 0));
		period = quarterNote * 4;
	}
	else {
		position = AudioEngine::audioSampleTimer;
		period = ((currentSong->timePerTimerTickBig * quarterNote) >> 32) * 4;
	}
	return (period == 0) ? 0 : static_cast<int32_t>((position % period) * 16384 / period);
}

constexpr int32_t kMaxKitSampleRows = 32;
constexpr int32_t kKitFileMax = 20;
PLACE_SDRAM_BSS uint8_t lastKitSamples[4 + kMaxKitSampleRows * (4 + kSongNameMax + kKitFileMax)];
int32_t lastKitSamplesLen = 0;
uint8_t lastKitActive[8];
int32_t lastKitActiveLen = 0;
int32_t lastBeat = -1000;
int32_t pendingKitRow = -1;    ///< Kit row whose sample to open (index in the clip's note rows)
int32_t pendingUsbOutput = -1; ///< Output (OUTPUTS index) whose USB bus to set
uint8_t pendingUsbBus = 0;

/// The kit clip being played, or nullptr
InstrumentClip* currentKitClip() {
	Clip* clip = glassClip();
	if (clip == nullptr || clip->type != ClipType::INSTRUMENT || clip->output == nullptr
	    || clip->output->type != OutputType::KIT) {
		return nullptr;
	}
	return static_cast<InstrumentClip*>(clip);
}

/// The sample a kit row plays from its first oscillator, or nullptr
AudioFile* rowSample(NoteRow* row) {
	if (row == nullptr || row->drum == nullptr || row->drum->type != DrumType::SOUND) {
		return nullptr;
	}
	auto* sound = static_cast<SoundDrum*>(row->drum);
	Source& source = sound->sources[0];
	if (sound->getSynthMode() == SynthMode::FM || source.oscType != OscType::SAMPLE
	    || source.ranges.getNumElements() < 1) {
		return nullptr;
	}
	AudioFileHolder* holder = source.ranges.getElement(0)->getAudioFileHolder();
	return holder != nullptr ? holder->audioFile : nullptr;
}

/// KIT_SAMPLES body: version, count, then per kit row playing a sample (note row order, bottom row first): its row
/// index, flags (2 selected), its name, and the sample's file name. KIT_ACTIVE: version, then 5 bytes of 7 bits, bit
/// n set while the nth of those rows is sounding.
int32_t buildKitSamples(uint8_t* out, uint8_t* active, int32_t& activeLen) {
	int32_t i = 0;
	out[i++] = kStateVersion;
	const int32_t countAt = i++;
	int32_t count = 0;
	uint32_t sounding = 0;
	InstrumentClip* clip = currentKitClip();
	if (clip != nullptr) {
		Drum* selected = glassDrum(static_cast<Kit*>(clip->output));
		for (int32_t r = 0; r < clip->noteRows.getNumElements() && count < kMaxKitSampleRows; r++) {
			NoteRow* row = clip->noteRows.getElement(r);
			AudioFile* file = rowSample(row);
			if (file == nullptr) {
				continue;
			}
			auto* sound = static_cast<SoundDrum*>(row->drum);
			out[i++] = std::min<int32_t>(r, 127);
			out[i++] = row->drum == selected ? 2 : 0;
			char name[kSongNameMax + 1];
			strncpy(name, sound->drumName.c_str(), kSongNameMax);
			name[kSongNameMax] = 0;
			i += putName(out + i, name);
			char const* path = file->filePath.get();
			char const* slash = strrchr(path, '/');
			char fileName[kKitFileMax + 1];
			strncpy(fileName, slash != nullptr ? slash + 1 : path, kKitFileMax);
			fileName[kKitFileMax] = 0;
			i += putName(out + i, fileName);
			if (sound->hasActiveVoices()) {
				sounding |= 1u << count;
			}
			count++;
		}
	}
	out[countAt] = count;
	active[0] = kStateVersion;
	activeLen = 1 + putPattern(active + 1, sounding);
	return i;
}

/// Send body under header if it changed from last (and remember it). Returns false if there wasn't room.
bool sendIfChanged(uint8_t const* header, uint8_t const* body, int32_t len, uint8_t* last, int32_t& lastLen, bool force,
                   int32_t space) {
	if (!force && len == lastLen && memcmp(body, last, len) == 0) {
		return true;
	}
	if (!sendFramed(*midiStateCable, header, false, body, len)) {
		return false;
	}
	memcpy(last, body, len);
	lastLen = len;
	return true;
}

/// The rest of the companion screen, after the waveform: knobs, transport, song and arranger. Returns true if it
/// should be polled (playback running, or a song view open), as these change without the display redrawing.
bool sendSongAndKnobs(bool force) {
	// Never while the card routine runs or a browser is open: loading a preset or song swaps sounds, params and outputs
	// over several steps, and redraws during it would read them half-built
	if (currentSong == nullptr || sdRoutineLock || browserIsOpen()) {
		if (browserIsOpen()) {
			panelForgetFlags(); // A preset load may put a new sound where the old one was
		}
		return false;
	}
	if (force) {
		lastParamsLen = lastTransportLen = lastOutputsLen = lastClipsLen = lastArrangerLen = lastClipPosLen = 0;
		lastUsbLen = 0;
		lastArrangerPos = -2;
	}
	uint8_t transport[sizeof(lastTransport)];
	const int32_t transportLen = buildTransport(transport);
	sendIfChanged(kTransportHeader, transport, transportLen, lastTransport, lastTransportLen, force, 40);

	paramsBodyLen = buildParams(paramsBody);
	sendIfChanged(kParamsHeader, paramsBody, paramsBodyLen, lastParams, lastParamsLen, force, 320);
	if (force) {
		lastGoldLen = 0;
	}
	uint8_t gold[kGoldBodyMax];
	const int32_t goldLen = buildGold(gold);
	sendIfChanged(kGoldHeader, gold, goldLen, lastGold, lastGoldLen, force, 0);
	if (force) {
		lastPanelLen = 0;
	}
	uint8_t panel[sizeof(lastPanel)];
	const int32_t panelLen = buildPanel(panel);
	sendIfChanged(kPanelHeader, panel, panelLen, lastPanel, lastPanelLen, force, 0);
	if (panel[1] == 3) {
		sendWaveExtras(force);
	}
	if (force) {
		lastSoundLen = 0;
	}
	uint8_t soundBody[sizeof(lastSound)];
	const int32_t soundLen = buildSound(soundBody);
	sendIfChanged(kSoundHeader, soundBody, soundLen, lastSound, lastSoundLen, force, 0);
	// An engine panel or the sound's settings are showing: watch them on their own fast timer, so a knob turned on
	// the Deluge moves them right away
	if ((panel[1] != 0 || soundBody[1] != 0 || mixerOn || goldIsMidi)
	    && !uiTimerManager.isTimerSet(TimerName::COMPANION_PANEL)) {
		uiTimerManager.setTimer(TimerName::COMPANION_PANEL, kPanelPollMs);
	}

	if (force) {
		lastKitSamplesLen = lastKitActiveLen = 0;
		lastBeat = -1000;
	}
	uint8_t kitSamples[sizeof(lastKitSamples)];
	uint8_t kitActive[sizeof(lastKitActive)];
	int32_t kitActiveLen = 0;
	const int32_t kitSamplesLen = buildKitSamples(kitSamples, kitActive, kitActiveLen);
	sendIfChanged(kKitSamplesHeader, kitSamples, kitSamplesLen, lastKitSamples, lastKitSamplesLen, force, 0);
	sendIfChanged(kKitActiveHeader, kitActive, kitActiveLen, lastKitActive, lastKitActiveLen, force, 0);

	uint8_t outputs[sizeof(lastOutputs)];
	const int32_t outputsLen = buildOutputs(outputs);
	sendIfChanged(kOutputsHeader, outputs, outputsLen, lastOutputs, lastOutputsLen, force, 320);
	uint8_t usb[sizeof(lastUsb)];
	const int32_t usbLen = buildUsb(usb);
	sendIfChanged(kUsbHeader, usb, usbLen, lastUsb, lastUsbLen, force, 0);

	const uint8_t view = viewCode();
	const bool songView = view == 1 || view == 2 || view == 3;
	if (songView) {
		// The beat, for the section glows: sent when it has moved on, the tablet runs it on at the tempo in between
		const int32_t beat = beatPhase4();
		const int32_t moved = (beat - lastBeat + 16384) % 16384;
		if (force || moved > 1024 || moved < 0) {
			const uint8_t body[3] = {kStateVersion, static_cast<uint8_t>((beat >> 7) & 0x7F),
			                         static_cast<uint8_t>(beat & 0x7F)};
			if (sendFramed(*midiStateCable, kBeatHeader, false, body, 3)) {
				lastBeat = beat;
			}
		}
	}
	if (view == 1 || view == 2 || force) {
		songBodyLen = buildClips(songBody);
		sendIfChanged(kClipsHeader, songBody, songBodyLen, lastClips, lastClipsLen, force, 400);
		uint8_t positions[sizeof(lastClipPos)];
		const int32_t positionsLen = buildClipPositions(positions);
		sendIfChanged(kClipPosHeader, positions, positionsLen, lastClipPos, lastClipPosLen, force, 60);
	}
	if (view == 3 || force) {
		uint8_t arranger[sizeof(lastArranger)];
		const int32_t arrangerLen = buildArranger(arranger);
		sendIfChanged(kArrangerHeader, arranger, arrangerLen, lastArranger, lastArrangerLen, force, 400);
		const bool arrangementPlaying = playbackHandler.isEitherClockActive() && currentPlaybackMode == &arrangement;
		int64_t start;
		int64_t width;
		arrangerWindow(start, width);
		const int64_t live = arrangementPlaying ? static_cast<int64_t>(arrangement.getLivePos()) : -1;
		// 0x3FFF = not playing, 0x3FFE = off the window
		const int32_t pos = live < 0                                  ? 0x3FFF
		                    : (live < start || live >= start + width) ? 0x3FFE
		                                                              : windowFraction(live, start, width);
		if (pos != lastArrangerPos) {
			const uint8_t body[3] = {kStateVersion, static_cast<uint8_t>((pos >> 7) & 0x7F),
			                         static_cast<uint8_t>(pos & 0x7F)};
			if (sendFramed(*midiStateCable, kArrangerPosHeader, false, body, 3)) {
				lastArrangerPos = pos;
			}
		}
	}
	return songView || playbackHandler.isEitherClockActive() || (paramsBodyLen > 2) || kitSamplesLen > 2;
}

// ---- Mixer: a strip per track, for Glass's MIXER page. Only while that page is open: 03 24 <1> about once a second
// keeps it going (it stops 3 s after the last), 03 24 <0> ends it. No audio code: these are the tracks' own settings.
//
// MIXER (0x5F) body: version, number of tracks, number of strips in this message, then per strip: its track (OUTPUTS
// index), flags, and the controls below, two bytes each. Everything on opening, then only the strips that changed.
// 03 25 <track> <control> <hi> <lo> moves a control; 03 26 <track> <action> is a button: 0 mute, 1 solo,
// 8 + control puts that control back to its default.
//
// Level and the rest live in each clip, so one move goes to the clip the track plays, and its other clips move by as
// much (LINK's way, whether or not the track is linked): launching another clip doesn't jump the level.
constexpr uint8_t kMixerHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x5F};
enum MixerControl : uint8_t {
	MIXER_LEVEL,
	MIXER_PAN,
	MIXER_HPF,
	MIXER_LPF,
	MIXER_REVERB,
	MIXER_DELAY,
	MIXER_SATURATION,
	NUM_MIXER_CONTROLS,
};
constexpr uint8_t kMixerSettings = 1; ///< It makes sound here (not MIDI or CV), so it has the controls
constexpr uint8_t kMixerHasHpf = 2;
constexpr uint8_t kMixerHasLpf = 4;
constexpr uint8_t kMixerMuted = 8;
constexpr uint8_t kMixerSolo = 16;
constexpr uint8_t kMixerArmed = 32; ///< About to start or stop
constexpr int32_t kMixerStripLen = 1 + 2 * NUM_MIXER_CONTROLS;
constexpr int32_t kMixerPolls = 2; ///< Every second COMPANION_PANEL poll: 30 ms

int32_t mixerCount = -1; ///< Tracks last sent, -1 = send every strip
PLACE_SDRAM_BSS uint8_t mixerSent[kMaxOutputs][kMixerStripLen];

struct PendingMixer {
	uint8_t track;
	uint8_t control; ///< A MixerControl, or for a button its action
	bool button;
	uint16_t pos;
};
constexpr int32_t kMaxPendingMixer = 16;
PendingMixer pendingMixer[kMaxPendingMixer];
int32_t numPendingMixer = 0;

/// Latest move of each control wins until the UI timer runs; buttons queue up
PLACE_SDRAM_TEXT void queueMixer(uint8_t track, uint8_t control, bool button, uint16_t pos) {
	if (!button) {
		for (int32_t k = 0; k < numPendingMixer; k++) {
			PendingMixer& p = pendingMixer[k];
			if (!p.button && p.track == track && p.control == control) {
				p.pos = pos;
				return;
			}
		}
	}
	if (numPendingMixer < kMaxPendingMixer) {
		pendingMixer[numPendingMixer++] = {track, control, button, pos};
	}
}

/// The clip whose settings the strip shows: the one the track plays (or last played), else its first
PLACE_SDRAM_TEXT Clip* mixerClip(Output* output) {
	Clip* clip = output->getActiveClip();
	return clip != nullptr ? clip : currentSong->getClipWithOutput(output);
}

/// Whether the arranger's mutes and solos are the ones that count now, rather than song view's
PLACE_SDRAM_TEXT bool mixerInArranger() {
	if (playbackHandler.playbackState) {
		return currentPlaybackMode == &arrangement;
	}
	return getRootUI() == &arrangerView || currentSong->lastClipInstanceEnteredStartPos != -1;
}

struct MixerParam {
	int32_t id;     ///< -1 = this track doesn't have it
	bool unpatched; ///< In the unpatched set, else the patched one
	int32_t neutral;
};

PLACE_SDRAM_TEXT MixerParam mixerParam(Output* output, int32_t control) {
	constexpr MixerParam kNone{-1, false, 0};
	if (output->type == OutputType::SYNTH) {
		Sound* sound = static_cast<SoundInstrument*>(output);
		const bool tb303 = sound->getSynthMode() == SynthMode::TB303;
		switch (control) {
		case MIXER_LEVEL:
			return {P::GLOBAL_VOLUME_POST_FX, false,
			        getParamFromUserValue(P::GLOBAL_VOLUME_POST_FX, kDefaultSoundVolumeUserValue)};
		case MIXER_PAN:
			return {P::LOCAL_PAN, false, 0};
		case MIXER_HPF: // The 303 has none
			return (!tb303 && knobAvailable(KnobRule::HPF, sound)) ? MixerParam{P::LOCAL_HPF_FREQ, false, INT32_MIN}
			                                                       : kNone;
		case MIXER_LPF: // The 303's is its cutoff
			return (tb303 || knobAvailable(KnobRule::LPF, sound)) ? MixerParam{P::LOCAL_LPF_FREQ, false, INT32_MAX}
			                                                      : kNone;
		case MIXER_REVERB:
			return {P::GLOBAL_REVERB_AMOUNT, false, INT32_MIN};
		case MIXER_DELAY:
			return {P::GLOBAL_DELAY_FEEDBACK, false, INT32_MIN};
		case MIXER_SATURATION:
			return {P::UNPATCHED_SATURATION, true, INT32_MIN};
		default:
			return kNone;
		}
	}
	GlobalEffectableForClip* effectable = nullptr;
	if (output->type == OutputType::KIT) {
		effectable = static_cast<Kit*>(output);
	}
	else if (output->type == OutputType::AUDIO) {
		effectable = static_cast<AudioOutput*>(output);
	}
	else {
		return kNone;
	}
	switch (control) {
	case MIXER_LEVEL: // As GlobalEffectable sets a new kit's and a new audio track's
		return {P::UNPATCHED_VOLUME, true, output->type == OutputType::KIT ? 0 : -536870912};
	case MIXER_PAN:
		return {P::UNPATCHED_PAN, true, 0};
	case MIXER_HPF:
		return effectable->hpfMode != FilterMode::OFF ? MixerParam{P::UNPATCHED_HPF_FREQ, true, INT32_MIN} : kNone;
	case MIXER_LPF:
		return effectable->lpfMode != FilterMode::OFF ? MixerParam{P::UNPATCHED_LPF_FREQ, true, INT32_MAX} : kNone;
	case MIXER_REVERB:
		return {P::UNPATCHED_REVERB_SEND_AMOUNT, true, INT32_MIN};
	case MIXER_DELAY:
		return {P::UNPATCHED_DELAY_AMOUNT, true, INT32_MIN};
	case MIXER_SATURATION:
		return {P::UNPATCHED_SATURATION, true, INT32_MIN};
	default:
		return kNone;
	}
}

/// The track's clip when it has settings to mix, else nullptr
PLACE_SDRAM_TEXT Clip* mixerSettingsClip(Output* output) {
	if (output->type != OutputType::SYNTH && output->type != OutputType::KIT && output->type != OutputType::AUDIO) {
		return nullptr;
	}
	Clip* clip = mixerClip(output);
	return clip != nullptr && clip->paramManager.containsAnyMainParamCollections() ? clip : nullptr;
}

PLACE_SDRAM_TEXT void buildMixerStrip(Output* output, bool arranger, uint8_t* out) {
	uint8_t flags = 0;
	if (arranger) {
		flags |=
		    (output->mutedInArrangementMode ? kMixerMuted : 0) | (output->soloingInArrangementMode ? kMixerSolo : 0);
	}
	else {
		flags |= kMixerMuted;
		for (int32_t c = 0; c < currentSong->sessionClips.getNumElements(); c++) {
			Clip* clip = currentSong->sessionClips.getClipAtIndex(c);
			if (clip->output != output) {
				continue;
			}
			if (clip->activeIfNoSolo || clip->soloingInSessionMode) {
				flags &= ~kMixerMuted;
			}
			flags |=
			    (clip->soloingInSessionMode ? kMixerSolo : 0) | (clip->armState != ArmState::OFF ? kMixerArmed : 0);
		}
	}
	memset(out, 0, kMixerStripLen);
	Clip* clip = mixerSettingsClip(output);
	if (clip != nullptr) {
		flags |= kMixerSettings;
		for (int32_t c = 0; c < NUM_MIXER_CONTROLS; c++) {
			const MixerParam param = mixerParam(output, c);
			if (param.id < 0) {
				continue;
			}
			flags |= (c == MIXER_HPF ? kMixerHasHpf : 0) | (c == MIXER_LPF ? kMixerHasLpf : 0);
			const int32_t value = param.unpatched ? clip->paramManager.getUnpatchedParamSet()->getValue(param.id)
			                                      : clip->paramManager.getPatchedParamSet()->getValue(param.id);
			put14(out + 1 + 2 * c, panelFromStandard(value));
		}
	}
	out[0] = flags;
}

/// Send the strips that changed (all of them after opening, or when a track came or went). Whatever there wasn't room
/// for goes on the next poll.
PLACE_SDRAM_TEXT void sendMixer() {
	PLACE_SDRAM_BSS static uint8_t body[3 + kMaxOutputs * (1 + kMixerStripLen)];
	int32_t count = 0;
	for (Output* o = currentSong->firstOutput; o != nullptr && count < kMaxOutputs; o = o->next) {
		count++;
	}
	const bool all = count != mixerCount;
	const bool arranger = mixerInArranger();
	int32_t i = 0;
	body[i++] = kStateVersion;
	body[i++] = count;
	const int32_t stripsAt = i++;
	int32_t strips = 0;
	int32_t n = 0;
	for (Output* o = currentSong->firstOutput; o != nullptr && n < count; o = o->next, n++) {
		uint8_t* strip = body + i + 1;
		buildMixerStrip(o, arranger, strip);
		if (all || memcmp(strip, mixerSent[n], kMixerStripLen) != 0) {
			body[i] = n;
			i += 1 + kMixerStripLen;
			strips++;
		}
	}
	body[stripsAt] = strips;
	if ((strips == 0 && !all) || !sendFramed(*midiStateCable, kMixerHeader, false, body, i)) {
		return;
	}
	mixerCount = count;
	for (int32_t k = stripsAt + 1; k < i; k += 1 + kMixerStripLen) {
		memcpy(mixerSent[body[k]], body + k + 1, kMixerStripLen);
	}
}

/// Move one control of a track, in every one of its clips
PLACE_SDRAM_TEXT void moveMixer(Output* output, int32_t control, int32_t value, MixerParam const& param) {
	Clip* clip = mixerSettingsClip(output);
	if (clip == nullptr) {
		return;
	}
	ModControllable* modControllable = output->toModControllable();
	char memory[MODEL_STACK_MAX_SIZE];
	if (control == MIXER_DELAY && !param.unpatched) {
		// A clip whose feedback still follows its amount gets its own first, each clip its own value. Setting the
		// amount below then finds nothing left to split
		deluge::link_clips::Suspend eachItsOwn;
		for (Clip* each : AllClips::everywhere(currentSong)) {
			if (each->output == output && each->paramManager.containsAnyMainParamCollections()) {
				splitDelayFeedback(setupModelStackWithThreeMainThingsButNoNoteRow(memory, currentSong, modControllable,
				                                                                  each, &each->paramManager));
			}
		}
	}
	ModelStackWithThreeMainThings* modelStack =
	    setupModelStackWithThreeMainThingsButNoNoteRow(memory, currentSong, modControllable, clip, &clip->paramManager);
	{
		deluge::link_clips::WholeTrack wholeTrack;
		if (param.unpatched) {
			setUnpatched(modelStack, param.id, value);
		}
		else {
			setPatched(modelStack, param.id, value);
		}
	}
	if (output->type != OutputType::AUDIO) {
		static_cast<Instrument*>(output)->beenEdited();
	}
	view.notifyParamAutomationOccurred(&clip->paramManager); // The gold knobs and an open menu follow
}

/// Mute, right away as on a mixer: the clip that plays stops, and the same one comes back in time when unmuted
PLACE_SDRAM_TEXT void muteMixer(Output* output) {
	if (mixerInArranger()) {
		arrangerView.toggleMute(output);
		return;
	}
	bool stopped = false;
	for (int32_t c = 0; c < currentSong->sessionClips.getNumElements(); c++) {
		Clip* clip = currentSong->sessionClips.getClipAtIndex(c);
		if (clip->output == output && (clip->activeIfNoSolo || clip->soloingInSessionMode)) {
			session.toggleClipStatus(clip, nullptr, true, kInternalButtonPressLatency);
			stopped = true;
			break; // A track plays one clip at a time, and this may have changed the list
		}
	}
	Clip* clip = output->getActiveClip();
	if (!stopped) {
		if (clip == nullptr || currentSong->sessionClips.getIndexForClip(clip) < 0) {
			clip = nullptr;
			for (int32_t c = 0; c < currentSong->sessionClips.getNumElements() && clip == nullptr; c++) {
				Clip* first = currentSong->sessionClips.getClipAtIndex(c);
				clip = first->output == output ? first : nullptr;
			}
		}
		if (clip != nullptr) {
			session.toggleClipStatus(clip, nullptr, true, kInternalButtonPressLatency);
		}
	}
	uiNeedsRendering(getCurrentUI(), 0xFFFFFFFF, 0xFFFFFFFF);
}

PLACE_SDRAM_TEXT void soloMixer(Output* output) {
	if (mixerInArranger()) {
		arrangerView.toggleSolo(output);
		return;
	}
	// The clip that's soloing or playing, else the one it last played, else its first
	Clip* pick = nullptr;
	int32_t best = 0;
	for (int32_t c = 0; c < currentSong->sessionClips.getNumElements(); c++) {
		Clip* clip = currentSong->sessionClips.getClipAtIndex(c);
		if (clip->output != output) {
			continue;
		}
		const int32_t rank = clip->soloingInSessionMode        ? 4
		                     : clip->activeIfNoSolo            ? 3
		                     : clip == output->getActiveClip() ? 2
		                                                       : 1;
		if (rank > best) {
			best = rank;
			pick = clip;
		}
	}
	if (pick != nullptr) {
		session.soloClipAction(pick, true, kInternalButtonPressLatency);
		uiNeedsRendering(getCurrentUI(), 0xFFFFFFFF, 0xFFFFFFFF);
	}
}

PLACE_SDRAM_TEXT void runPendingMixer() {
	const int32_t count = numPendingMixer;
	numPendingMixer = 0;
	if (currentSong == nullptr || browserIsOpen()) {
		return; // Loading a preset or song swaps tracks and params over several steps
	}
	for (int32_t k = 0; k < count; k++) {
		const PendingMixer p = pendingMixer[k];
		Output* output = currentSong->firstOutput;
		for (int32_t n = 0; output != nullptr && n < p.track; n++) {
			output = output->next;
		}
		if (output == nullptr) {
			continue;
		}
		if (p.button && p.control == 0) {
			muteMixer(output);
		}
		else if (p.button && p.control == 1) {
			soloMixer(output);
		}
		else {
			const int32_t control = p.button ? p.control - 8 : p.control;
			const MixerParam param =
			    control >= 0 && control < NUM_MIXER_CONTROLS ? mixerParam(output, control) : MixerParam{-1, false, 0};
			if (param.id >= 0) {
				moveMixer(output, control, p.button ? param.neutral : standardFromPanel(p.pos), param);
			}
		}
	}
	uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 10); // The rest of Glass follows
}

// ---- Tablet actions, run from the COMPANION_PICK UI timer (MIDI can arrive inside the SD card routine) ----
int32_t pendingMarkerType = -1; ///< Waveform drag: marker type (0-3 MarkerType, 6 start offset)
int32_t pendingMarkerFraction = 0;
int32_t pendingKnobX = -1; ///< Knob tap: its shortcut pad
int32_t pendingKnobY = 0;
int32_t pendingCommand = -1; ///< Top bar: 0 play, 1 record, 2 select, 3 back, 4 select left, 5 select right, 6 song
bool pendingCommandDown = false;
int32_t pendingClip = -1;        ///< Session clip to launch or stop
int32_t pendingOpenClip = -1;    ///< Session clip to open in its clip view (from song view)
int32_t pendingOpenLane = -1;    ///< Arranger: the track (output index) whose clip instance to open...
int32_t pendingOpenInstance = 0; ///< ...and which of its instances in the window, counted as ARRANGER lists them
int32_t pendingSection = -1;     ///< Section to launch
int32_t pendingLock = -1;        ///< 03 20: 0 MIRROR, 1 LOCK (run from the UI timer: a song load moves outputs)
int32_t pendingLockIndex = 0;
int32_t pendingLockRow = 127;
int32_t pendingModButton = -1; ///< Gold knob tap: the mod button to press

// ---- Knob moves from the tablet: any PARAMS knob or switch, and the gold knobs. Latest move of each wins until the UI
// timer runs; applied as a knob turn or menu change on the Deluge would make them, then PARAMS / GOLD answer.
struct PendingKnob {
	uint8_t group;
	uint8_t x;
	uint8_t y;
	uint16_t pos; ///< 14-bit position; a switch's choice
};
constexpr int32_t kMaxPendingKnobs = 8; ///< Fingers at once
PendingKnob pendingKnobs[kMaxPendingKnobs];
int32_t numPendingKnobs = 0;
int32_t pendingGold[kNumModButtons * 2];
uint32_t pendingGoldMask = 0;                          ///< Bit button * 2 + knob (1 upper, 0 lower)
PLACE_SDRAM_BSS uint8_t pendingCc[kNumModButtons * 2]; ///< 03 22: the CC to put on that gold knob
uint16_t pendingCcMask = 0;                            ///< Which of them, as pendingGoldMask
int8_t pendingCcNames = -1;                            ///< 03 23: send the CC names from this CC on

void queueKnob(uint8_t group, uint8_t x, uint8_t y, uint16_t pos) {
	for (int32_t k = 0; k < numPendingKnobs; k++) {
		PendingKnob& p = pendingKnobs[k];
		if (p.group == group && p.x == x && p.y == y) {
			p.pos = pos;
			return;
		}
	}
	if (numPendingKnobs < kMaxPendingKnobs) {
		pendingKnobs[numPendingKnobs++] = {group, x, y, pos};
	}
}

/// One knob or switch of PARAMS, set from the tablet. Only what PARAMS would show for this sound, and never a knob
/// whose pad would say CANT.
bool applyKnob(ModelStackWithThreeMainThings* modelStack, Sound* sound, ParamManagerForTimeline* params,
               const PendingKnob& k) {
	using deluge::dsp::drum_synth::DrumControls;
	using deluge::dsp::drum_synth::Patch;
	const int32_t pos = std::clamp<int32_t>(k.pos, 0, kPanelMax);
	const bool drumEngine = sound->sources[0].oscType == OscType::DRUM_SYNTH;
	const bool tb303 = sound->synthMode == SynthMode::TB303;
	if (k.group <= 6) {
		if ((k.group == 0 && drumEngine) || (k.group <= 3 && tb303)) {
			return false;
		}
		for (const KnobDef& knob : kKnobs) {
			if (knob.x != k.x || knob.y != k.y || knob.group != k.group) {
				continue;
			}
			if (!knobAvailable(knob.rule, sound)) {
				return false;
			}
			// Standard, pan and start offset all span the param's whole range, as PARAMS reads them
			if (knob.unpatched) {
				setUnpatched(modelStack, knob.param, standardFromPanel(pos));
			}
			else {
				setPatched(modelStack, knob.param, standardFromPanel(pos));
			}
			return true;
		}
		return false;
	}
	if (k.group == 7) {
		if (drumEngine) {
			const uint32_t param = drumShortcutParam(sound, k.x, k.y);
			if (param >= deluge::modulation::params::kNumParams
			    || deluge::dsp::drum_synth::drumSlotForParam(static_cast<int32_t>(param)) < 0) {
				return false;
			}
			setPatched(modelStack, static_cast<int32_t>(param), DrumControls::fromKnob(controlKnobFromPanel(pos)));
			return true;
		}
		if (tb303) {
			for (const Tb303Knob& t : kTb303Knobs) {
				if (t.x == k.x && t.y == k.y) {
					setPatched(modelStack, t.param, standardFromPanel(pos));
					return true;
				}
			}
		}
		return false;
	}
	if (k.group == 8) {
		// Switches: pos is the choice, as PARAMS numbers them
		if (drumEngine && isBrunoSound(sound)) {
			auto& patch = sound->sources[0].editDrumPatch();
			const bool chorus = sound->getModFXType() == ModFXType::BRUNO_CHORUS;
			if (k.x == 2 && k.y == 2) {
				deluge::bribe::switchWrite(modelStack, sound, Patch::BRUNO_SAW, pos != 0);
			}
			else if (k.x == 3 && k.y == 2) {
				deluge::bribe::switchWrite(modelStack, sound, Patch::BRUNO_PULSE, pos != 0);
			}
			else if (k.x == 4 && k.y == 0) {
				// As saved: FLAT, BOOST, 236, 754
				deluge::bribe::switchWrite(modelStack, sound, Patch::BRUNO_HPF, std::min<int32_t>(pos, 3));
			}
			else if (k.x == 4 && k.y == 1) {
				// On in the mode it had (the panel's chorus switch does the rest)
				applyPanel(modelStack, sound, params, PANEL_CHORUS,
				           pos ? std::clamp<int32_t>(sound->modfx.brunoChorusMode, 1, 3) : 0);
			}
			else if (k.x == 4 && k.y == 2 && chorus) {
				sound->modfx.brunoChorusMode = static_cast<uint8_t>(std::clamp<int32_t>(pos, 1, 3));
			}
			else {
				return false;
			}
			return true;
		}
		if (tb303 && k.x == 5 && k.y == 5) {
			// As the 303 filter menu: just the setting
			sound->tb303FilterMode = static_cast<deluge::dsp::tb303::FilterMode>(std::clamp<int32_t>(pos, 0, 2));
			return true;
		}
		if (tb303) {
			for (const Tb303Switch& w : kTb303Switches) {
				if (w.x == k.x && w.y == k.y) {
					deluge::gui::menu_item::tb303::setFishSwitch(sound, w.which, std::min<int32_t>(pos, w.max));
					return true;
				}
			}
		}
	}
	return false;
}

void runPendingKnobs() {
	const int32_t count = numPendingKnobs;
	numPendingKnobs = 0;
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	// Not while a browser is open: loading a preset swaps the sound over several steps
	if (count == 0 || browserIsOpen() || !currentSoundAndParams(sound, params)
	    || params->getPatchedParamSet() == nullptr) {
		return;
	}
	char memory[MODEL_STACK_MAX_SIZE];
	ModelStackWithThreeMainThings* modelStack = panelModelStack(memory, sound, params);
	bool any = false;
	for (int32_t k = 0; k < count; k++) {
		any |= applyKnob(modelStack, sound, params, pendingKnobs[k]);
	}
	if (any) {
		static_cast<Instrument*>(glassClip()->output)->beenEdited();
		// The gold knob lights and an open menu follow, as they do for automation
		view.notifyParamAutomationOccurred(params);
		uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 10); // Answer soon with where everything landed
	}
}

/// Locked on another sound: its mod button pair lights on Glass (the sound keeps its own lit pair); the hardware's
/// gold knobs keep turning what they turned
PLACE_SDRAM_TEXT void lockedModButton(int32_t button) {
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	if (button < 0 || button >= kNumModButtons || browserIsOpen()) {
		return;
	}
	if (MIDIInstrument* midi = glassMidi(params); midi != nullptr) {
		midi->modKnobMode = button;
		return;
	}
	if (!currentSoundAndParams(sound, params)) {
		return;
	}
	uint8_t* mode = sound->getModKnobMode();
	if (mode != nullptr) {
		*mode = button;
	}
}

/// Locked on another sound: a gold knob sets the param it holds on that sound directly, the way the knob would
/// (setCurrentValueInResponseToUserInput, so undo, snapshots, scenes, LINK and automation recording see it). Knobs
/// that hold a patch cable are left alone here.
PLACE_SDRAM_TEXT void runLockedGold(Sound* sound, ParamManagerForTimeline* params, uint32_t mask) {
	uint8_t* mode = sound->getModKnobMode();
	char memory[MODEL_STACK_MAX_SIZE];
	ModelStackWithThreeMainThings* modelStack = panelModelStack(memory, sound, params);
	bool any = false;
	for (int32_t k = 0; k < kNumModButtons * 2; k++) {
		if (!(mask & (1u << k))) {
			continue;
		}
		const int32_t button = k >> 1;
		const ParamDescriptor descriptor = sound->modKnobs[button][k & 1].paramDescriptor;
		if (!descriptor.isJustAParam()) {
			continue;
		}
		if (mode != nullptr) {
			*mode = button; // Its pair lights, as it would on the hardware
		}
		const int32_t p = descriptor.getJustTheParam();
		ModelStackWithAutoParam* withParam = p >= P::UNPATCHED_START
		                                         ? modelStack->getUnpatchedAutoParamFromId(p - P::UNPATCHED_START)
		                                         : modelStack->getPatchedAutoParamFromId(p);
		if (withParam == nullptr || withParam->autoParam == nullptr) {
			continue;
		}
		const int32_t knobPos = std::clamp<int32_t>(pendingGold[k], -64, 64);
		const int32_t value = withParam->paramCollection->knobPosToParamValue(knobPos, withParam);
		if (withParam->autoParam->getCurrentValue() != value) {
			if (p == P::GLOBAL_DELAY_FEEDBACK) {
				splitDelayFeedback(modelStack); // As a Glass move of the amount anywhere else
				withParam = modelStack->getPatchedAutoParamFromId(p);
			}
			withParam->autoParam->setCurrentValueInResponseToUserInput(value, withParam);
			any = true;
		}
	}
	if (any) {
		static_cast<Instrument*>(glassClip()->output)->beenEdited();
	}
	uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 10);
}

/// The same on a MIDI track: the CC the knob holds, sent out as a turn of the knob sends it
PLACE_SDRAM_TEXT void runLockedMidiGold(MIDIInstrument* midi, ParamManagerForTimeline* params, uint32_t mask) {
	char memory[MODEL_STACK_MAX_SIZE];
	ModelStackWithThreeMainThings* modelStack =
	    setupModelStackWithThreeMainThingsIncludingNoteRow(memory, currentSong, glassClip(), 0, nullptr, midi, params);
	for (int32_t k = 0; k < kNumModButtons * 2; k++) {
		if (!(mask & (1u << k))) {
			continue;
		}
		midi->modKnobMode = k >> 1;
		ModelStackWithAutoParam* withParam = midi->getParamFromModEncoder(k & 1, modelStack);
		if (withParam == nullptr || withParam->autoParam == nullptr) {
			continue; // No CC on it
		}
		const int32_t value =
		    withParam->paramCollection->knobPosToParamValue(std::clamp<int32_t>(pendingGold[k], -64, 64), withParam);
		if (withParam->autoParam->getCurrentValue() != value) {
			withParam->autoParam->setCurrentValueInResponseToUserInput(value, withParam);
		}
	}
	uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 10);
}

/// Put CCs on the gold knobs of the MIDI track Glass shows, as holding a knob and turning SELECT does: only what the
/// knob turns changes, so automation already recorded stays with its CC
PLACE_SDRAM_TEXT void runPendingCc() {
	const uint32_t mask = pendingCcMask;
	pendingCcMask = 0;
	ParamManagerForTimeline* params = nullptr;
	MIDIInstrument* midi = glassMidi(params);
	if (midi == nullptr) {
		return; // The track changed since
	}
	for (int32_t k = 0; k < kNumModButtons * 2; k++) {
		if (mask & (1u << k)) {
			// The mod wheel is its own number inside the Deluge, so CC 1 goes there, as in its own list
			const int32_t cc = pendingCc[k] == CC_EXTERNAL_MOD_WHEEL ? CC_NUMBER_Y_AXIS : pendingCc[k];
			midi->modKnobCCAssignments[(k >> 1) * kNumPhysicalModKnobs + (k & 1)] =
			    std::min<int32_t>(cc, CC_NUMBER_NONE);
			midi->editedByUser = true;
		}
	}
	if (view.activeModControllableModelStack.modControllable == static_cast<ModControllable*>(midi)) {
		view.setKnobIndicatorLevels(); // The lights beside the lit pair
	}
}

/// CC NAMES (0x61), a part at a time: version, the CC asked from, the CC to ask from next (127 at the end), 1 if the
/// track hides CCs with no name, how many follow, then each CC and its name from the track's MIDI device file
constexpr uint8_t kCcNamesHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x61};
PLACE_SDRAM_TEXT void sendCcNames() {
	const int32_t from = pendingCcNames;
	pendingCcNames = -1;
	ParamManagerForTimeline* params = nullptr;
	MIDIInstrument* midi = glassMidi(params);
	if (midi == nullptr || midiStateCable == nullptr) {
		return;
	}
	constexpr int32_t kNamesPerPart = 16;
	uint8_t body[5 + kNamesPerPart * (3 + kStateNameMax)];
	int32_t i = 5;
	int32_t n = 0;
	int32_t cc = from;
	for (; cc < kNumRealCCNumbers && n < kNamesPerPart; cc++) {
		const std::string_view label = midi->getNameFromCC(cc);
		if (!label.empty()) {
			char name[kStateNameMax + 1];
			snprintf(name, sizeof(name), "%.*s", static_cast<int>(label.size()), label.data());
			body[i++] = cc;
			i += putName(body + i, name);
			n++;
		}
	}
	body[0] = kStateVersion;
	body[1] = from;
	body[2] = cc < kNumRealCCNumbers ? cc : 127;
	body[3] = midi->hideUnlabeledCC ? 1 : 0;
	body[4] = n;
	sendFramed(*midiStateCable, kCcNamesHeader, false, body, i); // No room: Glass asks again
}

/// Gold knobs: the turn a hand on the knob would make to get there, through the Deluge's own knob path (popups, kit
/// affect all, notes held for parameter locks, MIDI follow feedback). A knob of another mod button selects that button
/// first, as only the lit pair turns.
PLACE_SDRAM_TEXT void runPendingGold() {
	const uint32_t mask = pendingGoldMask;
	pendingGoldMask = 0;
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	if (mask == 0 || browserIsOpen()) {
		return;
	}
	MIDIInstrument* midi = glassMidi(params);
	if (midi == nullptr && !currentSoundAndParams(sound, params)) {
		return;
	}
	if (!glassIsHardware()) {
		if (midi != nullptr) {
			runLockedMidiGold(midi, params, mask);
			return;
		}
		runLockedGold(sound, params, mask); // Locked on another sound: straight to its params
		return;
	}
	ModControllable* turned = midi != nullptr ? static_cast<ModControllable*>(midi) : sound;
	if (view.activeModControllableModelStack.modControllable != turned) {
		return; // The gold knobs turn something other than the sound GOLD shows (the kit, with affect entire)
	}
	uint8_t* mode = turned->getModKnobMode();
	if (mode == nullptr) {
		return;
	}
	for (int32_t k = 0; k < kNumModButtons * 2; k++) {
		if (!(mask & (1u << k))) {
			continue;
		}
		const int32_t button = k >> 1;
		const int32_t which = k & 1;
		if (*mode != button) {
			view.modButtonAction(button, true);
			view.modButtonAction(button, false);
			if (*mode != button) {
				continue; // It didn't take
			}
		}
		// AUTOSLICE: a slice knob moves in slices, ms or semitones, so go there in those clicks
		int32_t clicks;
		if (sound != nullptr && view.sliceKnobClicksTo(sound, params, button, which, pendingGold[k] + 64, &clicks)) {
			if (clicks != 0) {
				view.sliceStartOneMsClicks = true;
				view.modEncoderAction(which, clicks);
				view.sliceStartOneMsClicks = false;
			}
			continue;
		}
		const int32_t now = view.companionModKnobPos(which);
		if (now == INT32_MIN) {
			continue;
		}
		const int32_t offset = pendingGold[k] - now;
		if (offset == 0) {
			continue;
		}
		view.modEncoderAction(which, offset);
		// A turn stops at the middle on its way across. Glass sends where to go rather than clicks, so carry on past it
		const int32_t reached = view.companionModKnobPos(which);
		const bool between = (now < reached && reached < pendingGold[k]) || (pendingGold[k] < reached && reached < now);
		if (between && (reached == 0 || reached == -kKnobPosOffset)) { // (a patch cable's middle is -64)
			view.modEncoderAction(which, pendingGold[k] - reached);
			deluge::hid::encoders::modEncoderAt(which).clearCenterHold();
		}
	}
	uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 10);
}
// ---- Menu (the sound editor: a clip's menu, the song's, SHIFT + SELECT settings) on the companion, whole ----
// MENU (0x5A), one message per level, each sent when it changes: version, open (1), levels open, this level, flags
// (1 = a value being edited, not a list), selected entry (127 none), entry count, title, then per entry: flags (1 =
// opens a list of its own), name. A value being edited lists its options when it has named ones. All English.
// Closed: version, open 0. The tablet goes to an entry with 03 25 <level> <entry> <enter> (127 as the level: leave
// the menu), and turns the select knob with 03 26 <offset + 64>.
constexpr uint8_t kMenuHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x5A};
constexpr int32_t kMenuMaxLevels = 8;
constexpr int32_t kMenuMaxItems = 48;
constexpr int32_t kMenuNameMax = 24;
constexpr int32_t kMenuBodyMax = 8 + (kMenuNameMax + 1) + kMenuMaxItems * (kMenuNameMax + 2);

struct MenuLevel {
	void const* key;                  ///< The list or value this body was built for
	MenuItem* entries[kMenuMaxItems]; ///< A list's relevant items, to find a tapped one again
	int32_t count;                    ///< Entries in the body
	int32_t len;                      ///< Body length, 0 = not built
	uint32_t sentHash;                ///< Of the body as last sent, 0 = not sent
	uint32_t titleHash;               ///< Of the title the body was built with
	uint8_t body[kMenuBodyMax];
};
PLACE_SDRAM_BSS MenuLevel menuLevels[kMenuMaxLevels];
int32_t menuSentLevels = 0; ///< Levels the tablet was last told are open
bool menuWasOpen = false;

bool menuIsOpen() {
	return getCurrentUI() == &soundEditor && soundEditor.navigationDepth < kMenuMaxLevels;
}

/// The English of what a menu item shows as its name (its own string when that's what it shows, else only if certain)
std::string_view menuEnglish(MenuItem* item) {
	const std::string_view shown = item->getName();
	const auto own = deluge::l10n::getView(*deluge::l10n::chosenLanguage, item->name);
	const int16_t index = (own.data() == shown.data()) ? util::to_underlying(item->name) : resolveString(shown, true);
	return englishFor(shown, index);
}

int32_t putMenuName(uint8_t* out, std::string_view text) {
	int32_t n = 0;
	for (; n < kMenuNameMax && n < static_cast<int32_t>(text.size()) && text[n] != '\0'; n++) {
		const char c = text[n];
		out[1 + n] = (c >= 0x20 && c <= 0x7E) ? c : c == '\n' ? ' ' : '?';
	}
	out[0] = n;
	return n + 1;
}

uint32_t menuHash(uint8_t const* body, int32_t len) {
	uint32_t h = 2166136261u;
	for (int32_t i = 0; i < len; i++) {
		if (i != 2) { // The open level count is sent apart (see sendMenu)
			h = (h ^ body[i]) * 16777619u;
		}
	}
	return h | 1;
}

/// A level's title: its name, but a horizontal menu group (ENV, LFO, FILTERS, ARP...) has no name of its own
/// (STRING_FOR_NONE), so it goes by the title of the page it's on, as the OLED shows
std::string_view menuTitle(MenuItem* item) {
	if (item->name == deluge::l10n::String::STRING_FOR_NONE && item->isSubmenu()) {
		const std::string_view title = item->getTitle();
		return englishFor(title, resolveString(title, true));
	}
	return menuEnglish(item);
}

uint32_t textHash(std::string_view text) {
	uint32_t h = 2166136261u;
	for (const char ch : text) {
		h = (h ^ static_cast<uint8_t>(ch)) * 16777619u;
	}
	return h;
}

/// Build level k's body (item: what that level shows) if what it shows changed, else just its selection
void buildMenuLevel(int32_t k, int32_t levels, MenuItem* item) {
	MenuLevel& c = menuLevels[k];
	MenuItem* pathChild = k < soundEditor.navigationDepth ? soundEditor.menuItemNavigationRecord[k + 1] : nullptr;
	if (pathChild == &deluge::gui::menu_item::multiRangeMenu) {
		pathChild = deluge::gui::menu_item::multiRangeMenu.menuItemHeadingTo;
	}

	if (item->isSubmenu()) {
		auto* list = static_cast<deluge::gui::menu_item::Submenu*>(item);
		MenuItem* all[kMenuMaxItems];
		const int32_t total = list->companionItems(all, kMenuMaxItems);
		MenuItem* found[kMenuMaxItems];
		int32_t count = 0;
		for (int32_t e = 0; e < total; e++) {
			if (all[e]->isRelevant(soundEditor.currentModControllable, soundEditor.currentSourceIndex)) {
				found[count++] = all[e];
			}
		}
		MenuItem* target = pathChild != nullptr ? pathChild : list->companionFocused();
		int32_t selected = 127;
		for (int32_t e = 0; e < count; e++) {
			if (found[e] == target) {
				selected = e;
			}
		}
		const std::string_view title = menuTitle(item);
		const uint32_t titleHash = textHash(title);
		const bool same = c.len > 0 && c.key == item && c.count == count
		                  && memcmp(c.entries, found, count * sizeof(MenuItem*)) == 0 && c.body[4] == 0
		                  && c.titleHash == titleHash;
		if (!same) {
			memcpy(c.entries, found, count * sizeof(MenuItem*));
			c.key = item;
			c.titleHash = titleHash;
			c.count = count;
			int32_t i = 0;
			c.body[i++] = kStateVersion;
			c.body[i++] = 1;
			c.body[i++] = levels;
			c.body[i++] = k;
			c.body[i++] = 0;
			c.body[i++] = selected;
			c.body[i++] = count;
			i += putMenuName(c.body + i, title);
			for (int32_t e = 0; e < count; e++) {
				c.body[i++] = found[e]->isSubmenu() ? 1 : 0;
				i += putMenuName(c.body + i, menuEnglish(found[e]));
			}
			c.len = i;
		}
		c.body[2] = levels;
		c.body[5] = selected;
		return;
	}

	// A value being edited: its options, when it has named ones
	deluge::gui::menu_item::Selection* sel = item->asSelection();
	int32_t selected = 127;
	if (sel != nullptr) {
		selected = std::clamp<int32_t>(sel->getValue(), 0, 126);
	}
	if (c.len == 0 || c.key != item || c.body[4] != 1) {
		c.key = item;
		c.count = 0;
		int32_t i = 0;
		c.body[i++] = kStateVersion;
		c.body[i++] = 1;
		c.body[i++] = levels;
		c.body[i++] = k;
		c.body[i++] = 1;
		c.body[i++] = selected;
		const int32_t countAt = i++;
		i += putMenuName(c.body + i, menuEnglish(item));
		if (sel != nullptr) {
			const auto options = sel->getOptions();
			if (options.size() <= kMenuMaxItems) {
				for (std::string_view option : options) {
					c.body[i++] = 0;
					i += putMenuName(c.body + i, englishFor(option, resolveString(option, true)));
					c.count++;
				}
			}
		}
		c.body[countAt] = c.count;
		c.len = i;
	}
	c.body[2] = levels;
	c.body[5] = c.count > 0 ? selected : 127;
}

/// Send each menu level that changed, and the close when it shuts. Returns false if something must go again.
bool sendMenu(MIDICable& cable, bool force) {
	if (force) {
		for (auto& level : menuLevels) {
			level.sentHash = 0;
		}
		menuSentLevels = -1;
	}
	if (!menuIsOpen()) {
		if (!menuWasOpen) {
			return true;
		}
		const uint8_t closed[2] = {kStateVersion, 0};
		if (!sendFramed(cable, kMenuHeader, false, closed, 2)) {
			return false;
		}
		menuWasOpen = false;
		menuSentLevels = 0;
		for (auto& level : menuLevels) {
			level.sentHash = 0;
			level.len = 0;
			level.key = nullptr;
		}
		return true;
	}
	menuWasOpen = true;
	// A horizontal menu edits its focused setting in place: that setting goes as one more level, a value
	MenuItem* across = openHorizontalMenu() != nullptr ? menuEditedItem() : nullptr;
	if (soundEditor.navigationDepth + 1 >= kMenuMaxLevels) {
		across = nullptr;
	}
	const int32_t levels = soundEditor.navigationDepth + 1 + (across != nullptr ? 1 : 0);
	bool ok = true;
	for (int32_t k = 0; k < levels; k++) {
		buildMenuLevel(k, levels, k <= soundEditor.navigationDepth ? soundEditor.menuItemNavigationRecord[k] : across);
		MenuLevel& c = menuLevels[k];
		const uint32_t hash = menuHash(c.body, c.len);
		// The deepest level also carries a change in how many are open (going back leaves the rest as they were)
		if (hash == c.sentHash && !(k == levels - 1 && levels != menuSentLevels)) {
			continue;
		}
		if (!sendFramed(cable, kMenuHeader, false, c.body, c.len)) {
			ok = false;
			break;
		}
		c.sentHash = hash;
		if (k == levels - 1) {
			menuSentLevels = levels;
		}
	}
	for (int32_t k = levels; k < kMenuMaxLevels; k++) {
		menuLevels[k].sentHash = 0; // Closed: whatever opens there next goes again
	}
	return ok;
}

// The tablet's menu action, run from the UI timer like a hand on the buttons. pendingMenu: 0 none, 1 go to entry
// pendingMenuEntry of level pendingMenuLevel (BACK up to it, turn the select knob to the entry, then SELECT if
// pendingMenuEnter), 2 leave the menu (BACK until it closes). pendingMenuTurn: select knob turns waiting.
int32_t pendingMenu = 0;
int32_t pendingMenuLevel = 0;
int32_t pendingMenuEntry = 0;
bool pendingMenuEnter = false;
bool pendingMenuFinish = false; ///< The held button is the last step
int32_t pendingMenuSteps = 0;
int32_t pendingMenuTurn = 0;
deluge::hid::Button pendingMenuButton = deluge::hid::button::BACK;
bool pendingMenuDown = false;

/// Press a button: it's let go on the next run. Returns true to run again.
bool pressMenuButton(deluge::hid::Button button, bool last) {
	const ActionResult result = Buttons::buttonAction(button, true, sdRoutineLock);
	if (result == ActionResult::REMIND_ME_OUTSIDE_CARD_ROUTINE) {
		return true;
	}
	pendingMenuButton = button;
	pendingMenuDown = true;
	pendingMenuFinish = last;
	return true;
}

bool runPendingMenu() {
	if (pendingMenuPick >= 0 && !pendingMenuDown && !sdRoutineLock) {
		// An option of the open setting: one turn of the select knob straight to it, as the menu's option tiles do
		const int32_t pick = pendingMenuPick;
		pendingMenuPick = -1;
		if (getCurrentUI() == &soundEditor && currentUIMode == UI_MODE_NONE) {
			MenuItem* edited = menuEditedItem();
			deluge::gui::menu_item::Selection* sel = edited != nullptr ? edited->asSelection() : nullptr;
			if (sel != nullptr && pick < static_cast<int32_t>(sel->getOptions().size())) {
				companionSelectTurn(pick - sel->getValue());
				if (pendingMenuPickLeave) {
					pendingMenu = 2; // Then BACK until the menu closes
					pendingMenuSteps = 0;
					pendingMenuTurn = 0;
					return true;
				}
			}
		}
	}
	if (pendingMenu == 0 && pendingMenuTurn == 0 && !pendingMenuDown) {
		return false;
	}
	if (sdRoutineLock) {
		return true; // Card routine running: try again after it
	}
	if (pendingMenuDown) {
		const ActionResult result = Buttons::buttonAction(pendingMenuButton, false, sdRoutineLock);
		if (result == ActionResult::REMIND_ME_OUTSIDE_CARD_ROUTINE) {
			return true;
		}
		pendingMenuDown = false;
		if (pendingMenuFinish) {
			pendingMenu = 0;
			pendingMenuFinish = false;
		}
		return pendingMenu != 0 || pendingMenuTurn != 0;
	}
	if (getCurrentUI() != &soundEditor || currentUIMode != UI_MODE_NONE) {
		pendingMenu = 0;
		pendingMenuTurn = 0;
		return false;
	}
	if (pendingMenu == 0) {
		const int32_t turn = pendingMenuTurn;
		pendingMenuTurn = 0;
		companionSelectTurn(turn);
		return false;
	}
	pendingMenuTurn = 0; // A jump replaces knob turns still waiting
	if (++pendingMenuSteps > 2 * kMenuMaxLevels + 4) {
		pendingMenu = 0;
		return false;
	}
	if (pendingMenu == 2 || soundEditor.navigationDepth > pendingMenuLevel) {
		return pressMenuButton(deluge::hid::button::BACK, false);
	}
	MenuItem* item = soundEditor.getCurrentMenuItem();
	MenuLevel& c = menuLevels[pendingMenuLevel];
	if (soundEditor.navigationDepth != pendingMenuLevel || !item->isSubmenu() || c.key != item || c.body[4] != 0
	    || pendingMenuEntry >= c.count) {
		pendingMenu = 0; // Not the list the tablet saw (it went back past it, or changed): do nothing rather than guess
		return false;
	}
	auto* list = static_cast<deluge::gui::menu_item::Submenu*>(item);
	if (auto* across = openHorizontalMenu()) {
		// The select knob would edit the focused setting here, not move along: focus the entry itself
		pendingMenu = 0;
		across->companionFocus(c.entries[pendingMenuEntry], pendingMenuEnter);
		return false;
	}
	MenuItem* focused = list->companionFocused();
	int32_t at = -1;
	for (int32_t e = 0; e < c.count; e++) {
		if (c.entries[e] == focused) {
			at = e;
		}
	}
	if (at < 0) {
		pendingMenu = 0;
		return false;
	}
	if (at != pendingMenuEntry) {
		soundEditor.selectEncoderAction(static_cast<int8_t>(pendingMenuEntry - at));
	}
	if (!pendingMenuEnter) {
		pendingMenu = 0;
		return false;
	}
	return pressMenuButton(deluge::hid::button::SELECT_ENC, true);
}

// ---- CPU stream (host 03 12 <period>, reply 0x59 CPU) ----
// Raw running totals, so a computer can work out load over any window from two messages. Separate from the
// subscription above: building the companion screen's state costs CPU, which would show up in what's measured.
constexpr uint8_t kCpuHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x59};
constexpr uint8_t kCpuVersion = 2;
constexpr int32_t kCpuBodyMax = 328 + deluge::cpu_meter::kNumKinds * 18 + deluge::cpu_meter::kNumSections * 9;
MIDICable* cpuCable = nullptr;
uint32_t cpuUntil = 0;
int32_t cpuPeriodMs = 100;
uint8_t cpuSeq = 0;

int32_t put28(uint8_t* out, uint32_t v) {
	out[0] = (v >> 21) & 0x7F;
	out[1] = (v >> 14) & 0x7F;
	out[2] = (v >> 7) & 0x7F;
	out[3] = v & 0x7F;
	return 4;
}

int32_t put14(uint8_t* out, uint32_t v) {
	v = std::min<uint32_t>(v, 0x3FFF);
	out[0] = (v >> 7) & 0x7F;
	out[1] = v & 0x7F;
	return 2;
}

/// Free bytes in a memory region, and its biggest free block (empty spaces are kept sorted by length)
void regionFree(int32_t region, uint32_t& total, uint32_t& largest) {
	auto& spaces = GeneralMemoryAllocator::get().regions[region].emptySpaces;
	total = 0;
	largest = 0;
	for (int32_t i = 0; i < spaces.getNumElements(); i++) {
		auto* record = static_cast<EmptySpaceRecord*>(spaces.getElementAddress(i));
		total += record->length;
		largest = std::max(largest, record->length);
	}
}

int32_t buildCpu(uint8_t* out) {
	namespace cpu = deluge::cpu_meter;
	int32_t i = 0;
	out[i++] = kCpuVersion;
	out[i++] = cpuSeq;
	cpuSeq = (cpuSeq + 1) & 0x7F;
	out[i++] = playbackHandler.isEitherClockActive() ? 1 : 0;
	for (const cpu::Counter* c : {&cpu::audio, &cpu::voices, &cpu::drumSynth}) {
		i += put28(out + i, c->ticks);
		i += put28(out + i, c->samples);
	}
	i += put28(out + i, cpu::peakTicks);
	i += put14(out + i, cpu::peakSamples);
	i += put14(out + i, cpu::maxRenderSamples);
	cpu::clearPeak();
	i += put14(out + i, AudioEngine::getNumVoices());
	i += put14(out + i, AudioEngine::getNumAudio());
	out[i++] = std::clamp<int32_t>(AudioEngine::cpuDireness, 0, 127);
	i += put28(out + i, cpu::culls);
	uint32_t total, largest;
	regionFree(MEMORY_REGION_INTERNAL, total, largest);
	i += put28(out + i, total);
	i += put28(out + i, largest);
	regionFree(MEMORY_REGION_INTERNAL_SMALL, total, largest);
	i += put28(out + i, total);
	i += put28(out + i, largest);
	// SDRAM: general and small-object regions (sample cache, the stealable region, isn't counted: it fills by design)
	regionFree(MEMORY_REGION_EXTERNAL, total, largest);
	i += put28(out + i, total);
	i += put28(out + i, largest);
	regionFree(MEMORY_REGION_EXTERNAL_SMALL, total, largest);
	i += put28(out + i, total);
	i += put28(out + i, largest);
	const int32_t countAt = i++;
	int32_t count = 0;
	for (int32_t k = 0; k < cpu::kNumKinds; k++) {
		if (cpu::kinds[k].samples == 0) {
			continue; // Never played since power on
		}
		out[i++] = k;
		i += put28(out + i, cpu::kinds[k].ticks);
		i += put28(out + i, cpu::kinds[k].samples);
		count++;
	}
	out[countAt] = count;
	// v2: whole Sound::render per kind (voices plus the row's own processing), then the parts of the render
	const int32_t soundCountAt = i++;
	count = 0;
	for (int32_t k = 0; k < cpu::kNumKinds; k++) {
		if (cpu::soundKinds[k].samples == 0) {
			continue;
		}
		out[i++] = k;
		i += put28(out + i, cpu::soundKinds[k].ticks);
		i += put28(out + i, cpu::soundKinds[k].samples);
		count++;
	}
	out[soundCountAt] = count;
	out[i++] = cpu::kNumSections;
	for (const cpu::Counter& c : cpu::sections) {
		i += put28(out + i, c.ticks);
		i += put28(out + i, c.samples);
	}
	return i;
}

// ---- RAM map (host 03 13 <region>, reply 0x70 RAMMAP) ----
// A developer message, numbered well clear of the companion screen's 0x4x / 0x5x ones.
// Walks one memory region's spaces and sends its live allocations grouped by exact size, biggest total first, so a
// computer can tell what a kit's rows are made of by comparing maps. Same layout the allocator keeps: a 4-byte
// header (type | size) before each space, a 4-byte footer after it.
constexpr uint8_t kRamMapHeader[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x70};
constexpr int32_t kRamMapSizes = 160; ///< Distinct sizes kept; the rest go in one "other" total
constexpr int32_t kRamMapSend = 48;   ///< Sizes sent
int32_t pendingRamMap = -1;

int32_t buildRamMap(int32_t region, uint8_t* out) {
	struct Bucket {
		uint32_t size;
		uint32_t count;
	};
	PLACE_SDRAM_BSS static Bucket buckets[kRamMapSizes];
	int32_t numBuckets = 0;
	uint32_t otherBytes = 0;
	uint32_t otherCount = 0;
	uint32_t allocatedBytes = 0;
	uint32_t allocatedCount = 0;
	uint32_t stealableBytes = 0;
	uint32_t emptyBytes = 0;
	bool corrupt = false;

	MemoryRegion& r = GeneralMemoryAllocator::get().regions[region];
	uint32_t address = r.start + 8;
	for (int32_t guard = 0; address < r.end && guard < 200000; guard++) {
		const uint32_t header = *reinterpret_cast<uint32_t*>(address - 4);
		const uint32_t size = header & SPACE_SIZE_MASK;
		const uint32_t type = header & SPACE_TYPE_MASK;
		if (size == 0 || address + size > r.end + 8) {
			corrupt = true;
			break;
		}
		if (type == SPACE_HEADER_ALLOCATED) {
			allocatedBytes += size;
			allocatedCount++;
			int32_t b = 0;
			while (b < numBuckets && buckets[b].size != size) {
				b++;
			}
			if (b < numBuckets) {
				buckets[b].count++;
			}
			else if (numBuckets < kRamMapSizes) {
				buckets[numBuckets++] = {size, 1};
			}
			else {
				otherBytes += size;
				otherCount++;
			}
		}
		else if (type == SPACE_HEADER_STEALABLE) {
			stealableBytes += size;
		}
		else {
			emptyBytes += size;
		}
		address += size + 8;
	}
	// Biggest total first
	std::sort(buckets, buckets + numBuckets,
	          [](const Bucket& a, const Bucket& b) { return uint64_t{a.size} * a.count > uint64_t{b.size} * b.count; });
	const int32_t sent = std::min(numBuckets, kRamMapSend);
	for (int32_t b = sent; b < numBuckets; b++) {
		otherBytes += buckets[b].size * buckets[b].count;
		otherCount += buckets[b].count;
	}

	int32_t i = 0;
	out[i++] = 1; // Version
	out[i++] = region;
	out[i++] = corrupt ? 1 : 0;
	i += put28(out + i, r.end - r.start);
	i += put28(out + i, allocatedBytes);
	i += put28(out + i, allocatedCount);
	i += put28(out + i, emptyBytes);
	i += put28(out + i, stealableBytes);
	i += put28(out + i, otherBytes);
	i += put28(out + i, otherCount);
	out[i++] = sent;
	for (int32_t b = 0; b < sent; b++) {
		i += put28(out + i, buckets[b].size);
		i += put28(out + i, buckets[b].count);
	}
	return i;
}

} // namespace

void HIDSysex::sendCpu() {
	if (cpuCable == nullptr) {
		return;
	}
	if (AudioEngine::audioSampleTimer > cpuUntil) {
		cpuCable = nullptr; // No keepalive: stop
		return;
	}
	// Keep the per-voice timing on while streaming, as the CPU load menu does
	deluge::cpu_meter::rendersToTimeVoices = deluge::cpu_meter::kRendersPerRefresh;
	if (pendingRamMap >= 0 && cpuCable->sendBufferSpace() >= 11 + 7 * 4 + kRamMapSend * 8 + 24) {
		uint8_t map[3 + 7 * 4 + 1 + kRamMapSend * 8];
		const int32_t len = buildRamMap(pendingRamMap, map);
		if (sendFramed(*cpuCable, kRamMapHeader, false, map, len)) {
			pendingRamMap = -1;
		}
	}
	if (cpuCable->sendBufferSpace() >= kCpuBodyMax + 24) {
		uint8_t body[kCpuBodyMax];
		const int32_t len = buildCpu(body);
		sendFramed(*cpuCable, kCpuHeader, false, body, len);
	}
	uiTimerManager.setTimer(TimerName::COMPANION_CPU, cpuPeriodMs);
}

namespace {} // namespace

void HIDSysex::requestState(MIDICable& cable, uint8_t* data, int32_t len) {
	if (len < 3) {
		return;
	}
	if (data[2] == 48) {
		// 48 <command> ... = Glass CPU share (processing/sound/share_link.h), from the Mac app that plays tracks for us
		deluge::share::received(cable, &data[3], len - 3);
		return;
	}
	if (data[2] == 19) {
		// 19 <region> = send one 0x70 RAMMAP of that memory region (1 internal, 2 external, 3 external small,
		// 4 internal small), from the CPU stream's timer so it never runs inside an allocation
		if (len >= 4 && data[3] >= 1 && data[3] <= 4) {
			pendingRamMap = data[3];
			if (cpuCable == nullptr) {
				cpuCable = &cable;
				cpuUntil = AudioEngine::audioSampleTimer + kSampleRate;
			}
			uiTimerManager.setTimer(TimerName::COMPANION_CPU, 1);
		}
		return;
	}
	if (data[2] == 18) {
		// 18 <period> = stream 0x59 CPU every period x 10 ms (0 stops). Repeat about once a second to keep it going:
		// it stops 3 s after the last one. Doesn't subscribe to the rest of the companion screen.
		if (len < 4 || data[3] == 0) {
			cpuCable = nullptr;
			return;
		}
		const bool wasStreaming = cpuCable == &cable && AudioEngine::audioSampleTimer <= cpuUntil;

		cpuCable = &cable;
		cpuUntil = AudioEngine::audioSampleTimer + 3 * kSampleRate;
		cpuPeriodMs = std::clamp<int32_t>(data[3] * 10, 20, 1000);
		if (!wasStreaming) {
			deluge::cpu_meter::rendersToTimeVoices = deluge::cpu_meter::kRendersPerRefresh;
			deluge::cpu_meter::clearPeak();
			uiTimerManager.setTimer(TimerName::COMPANION_CPU, cpuPeriodMs);
		}
		return;
	}
	if (data[2] >= 3 && data[2] <= 5) {
		// Preset browser: 3 <hi> <lo> = go to that item (absolute index, as in BROWSER), like turning the select knob
		// to it; 4 = press SELECT (load / open folder); 5 = press BACK. Run from the UI timer, like the picker.
		if (data[2] == 3) {
			if (len < 5) {
				return;
			}
			pendingBrowserItem = (data[3] << 7) | data[4];
			pendingBrowser = 1;
		}
		else {
			pendingBrowser = data[2] == 4 ? 2 : 3;
		}
		pendingButtonDown = false;
		uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		return;
	}
	if (data[2] == 13) {
		// 13 <control> <hi> <lo> = move a BRUNO106 panel control there (latest move wins until the UI timer runs)
		if (len >= 6 && data[3] < NUM_PANEL) {
			pendingPanel[data[3]] = (data[4] << 7) | data[5];
			pendingPanelMask |= uint64_t{1} << data[3];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 14) {
		// 14 <control> <hi> <lo> = move a BROPHET panel control there
		if (len >= 6 && data[3] < kNumBrophetPanel) {
			pendingBrophet[data[3]] = (data[4] << 7) | data[5];
			pendingBrophetMask |= uint64_t{1} << data[3];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 15) {
		// 15 <control> <hi> <lo> = move a WAVE panel control there
		if (len >= 6 && data[3] < kNumWavePanel) {
			pendingWave[data[3]] = (data[4] << 7) | data[5];
			pendingWaveMask |= uint64_t{1} << data[3];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 20) {
		// 20 <panel> <control> <hi> <lo> = move a table built panel's control there (panels 4 to kLastTablePanel).
		// Moves for another panel than the waiting ones replace them.
		if (len >= 7 && data[3] >= 4 && data[3] <= kLastTablePanel && data[4] < kMaxDrumPanel) {
			if (data[3] != pendingDrumKind) {
				pendingDrumMask = 0;
				pendingDrumKind = data[3];
			}
			pendingDrum[data[4]] = (data[5] << 7) | data[6];
			pendingDrumMask |= uint64_t{1} << data[4];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 21) {
		// 21 <row> = select that kit row (its note row index), as auditioning it would, without a sound
		if (len >= 4) {
			pendingDrumRow = data[3];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 22) {
		// 22 <row> <on> = press (1) or release (0) that kit row's audition, as its audition pad would
		if (len >= 5 && numPendingAuditions < kMaxPendingAuditions) {
			pendingAuditions[numPendingAuditions++] = {data[3], data[4] != 0};
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 23 || data[2] == 24) {
		// 23 <panel> <control> = a panel control was touched: light the mod button whose gold knobs turn it.
		// 24 <panel> <control> = the same, and open its setting (SHIFT + its shortcut pad).
		if (len >= 5 && data[3] >= 1 && data[3] <= kLastTablePanel) {
			pendingTouchKind = data[3];
			pendingTouchId = data[4];
			pendingTouchShortcut = data[2] == 24;
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 16) {
		// 16 <group> <x> <y> <hi> <lo> = set that PARAMS knob to a 14-bit position (a switch: to that choice)
		if (len >= 8 && data[3] <= 8 && data[4] < kDisplayWidth && data[5] < kDisplayHeight) {
			queueKnob(data[3], data[4], data[5], (data[6] << 7) | data[7]);
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 17) {
		// 17 <button> <knob> <hi> <lo> = turn that gold knob (1 upper, 0 lower) to a knob position, plus 8192
		if (len >= 7 && data[3] < kNumModButtons && data[4] <= 1) {
			const int32_t k = data[3] * 2 + data[4];
			pendingGold[k] = std::clamp<int32_t>(((data[5] << 7) | data[6]) - 8192, -192, 64);
			pendingGoldMask |= 1u << k;
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 12) {
		// 12 <button> = press that mod button, so the gold knobs turn its pair
		if (len >= 4 && data[3] < kNumModButtons) {
			pendingModButton = data[3];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 30) {
		// 30 <output> <bus> = set that output's USB bus: 0 the main mix, 1-3 channels 3-4, 5-6, 7-8
		if (len >= 5 && data[4] <= deluge::usb_audio::kNumTrackBuses) {
			pendingUsbOutput = data[3];
			pendingUsbBus = data[4];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 32) {
		// 03 20 00 = MIRROR, 03 20 01 <hi> <lo> <row> = LOCK on that track (and kit row, 127 = its selected one)
		if (len >= 4 && (data[3] == 0 || len >= 7)) {
			pendingLock = data[3] != 0 ? 1 : 0;
			pendingLockIndex = data[3] != 0 ? (data[4] << 7) | data[5] : 0;
			pendingLockRow = data[3] != 0 ? data[6] : 127;
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 33) {
		// 33 <button> <how> = one of the row of Deluge buttons (glass_buttons::Id and How)
		if (len >= 5) {
			deluge::glass_buttons::queue(data[3], data[4]);
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 34) {
		// 34 <button> <knob> <cc> = put that CC on a MIDI track's gold knob (1 upper, 0 lower), numbered as in GOLD
		if (len >= 6 && data[3] < kNumModButtons && data[4] <= 1 && data[5] < 0x80) { // (not the end byte)
			const int32_t k = data[3] * 2 + data[4];
			pendingCc[k] = data[5];
			pendingCcMask |= 1u << k;
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 35) {
		// 35 <cc> = send the names of the MIDI track's CCs, from that one on
		if (len >= 4 && data[3] < 0x80) {
			pendingCcNames = std::min<int32_t>(data[3], kNumRealCCNumbers);
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 36) {
		// 36 <on> = the mixer page is open (repeat about once a second) or closed
		if (len >= 4) {
			const bool was = mixerOn && AudioEngine::audioSampleTimer <= mixerUntil;
			mixerOn = data[3] != 0;
			mixerUntil = AudioEngine::audioSampleTimer + 3 * kSampleRate;
			if (mixerOn && (!was || data[3] == 2)) {
				mixerCount = -1; // Every strip (2 = asked for again)
			}
			if (mixerOn && !uiTimerManager.isTimerSet(TimerName::COMPANION_PANEL)) {
				uiTimerManager.setTimer(TimerName::COMPANION_PANEL, 1);
			}
		}
		return;
	}
	if (data[2] == 37) {
		// 37 <track> <control> <hi> <lo> = move a mixer control there
		if (len >= 7 && data[4] < NUM_MIXER_CONTROLS) {
			queueMixer(data[3], data[4], false, (data[5] << 7) | data[6]);
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 38) {
		// 38 <track> <action> = a mixer button: 0 mute, 1 solo, 8 + control back to its default
		if (len >= 5) {
			queueMixer(data[3], data[4], true, 0);
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 31) {
		// 31 0 <hi> <lo> = from song view, open that session clip in its clip view (as a tap on its pads);
		// 31 1 <track> <n> = from the arranger, open the clip of that track's n-th instance in the window
		if (len >= 6) {
			if (data[3] == 0) {
				pendingOpenClip = (data[4] << 7) | data[5];
			}
			else if (data[3] == 1) {
				pendingOpenLane = data[4];
				pendingOpenInstance = data[5];
			}
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 11) {
		// 11 <row> = select that kit row and open its sample's waveform (SHIFT + the sample start pad)
		if (len >= 4) {
			pendingKitRow = data[3];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] >= 6 && data[2] <= 10) {
		// 6 <marker> <hi> <lo> = drag a waveform marker to that 14-bit fraction of the window; 7 <x> <y> = open the
		// setting on that shortcut pad (a knob tap); 8 <command> = top bar button; 9 <hi> <lo> = launch or stop that
		// session clip; 10 <section> = launch that section
		switch (data[2]) {
		case 6:
			if (len < 6) {
				return;
			}
			pendingMarkerType = data[3];
			pendingMarkerFraction = (data[4] << 7) | data[5];
			break;
		case 7:
			if (len < 5) {
				return;
			}
			// Shortcut pads are on the main grid: anything else would index past the shortcut tables
			if (data[3] >= kDisplayWidth || data[4] >= kDisplayHeight) {
				return;
			}
			pendingKnobX = data[3];
			pendingKnobY = data[4];
			break;
		case 8:
			if (len < 4) {
				return;
			}
			pendingCommand = data[3];
			pendingCommandDown = false;
			break;
		case 9:
			if (len < 5) {
				return;
			}
			pendingClip = (data[3] << 7) | data[4];
			break;
		default:
			if (len < 4) {
				return;
			}
			pendingSection = data[3];
			break;
		}
		uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		return;
	}
	if (data[2] == 27) {
		// 27 <control> <hi> <lo> = move a SOUND control there
		if (len >= 6 && data[3] < kNumSound) {
			pendingSound[data[3]] = (data[4] << 7) | data[5];
			pendingSoundMask[data[3] / 64] |= uint64_t{1} << (data[3] % 64);
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 28) {
		// 28 <which> = open a setting on the Deluge (0 SYNTH MODE, 1 osc 1 type, 2 osc 2 type)
		if (len >= 4) {
			pendingOpenSetting = data[3];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 29) {
		// 29 <option> <leave> = pick that option of the open setting, then leave the menu if leave is 1
		if (len >= 5) {
			pendingMenuPick = data[3];
			pendingMenuPickLeave = data[4] != 0;
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 25) {
		// 25 <level> <entry> <enter> = go to that entry of that open menu level (BACK up to it, turn to it), then
		// press SELECT if enter is 1; 127 as the level = leave the menu
		if (len >= 6) {
			pendingMenu = data[3] == 127 ? 2 : 1;
			pendingMenuLevel = data[3];
			pendingMenuEntry = data[4];
			pendingMenuEnter = data[5] != 0;
			pendingMenuSteps = 0;
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 26) {
		// 26 <offset + 64> = turn the select knob that far in the open menu
		if (len >= 4) {
			pendingMenuTurn += static_cast<int32_t>(data[3]) - 64;
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	if (data[2] == 2) {
		// Tapped a picker tile: choose that option from the UI timer, like a select press (MIDI arrives on a task
		// that can run inside the SD card routine)
		if (len >= 4) {
			pendingPick = data[3];
			uiTimerManager.setTimer(TimerName::COMPANION_PICK, 1);
		}
		return;
	}
	const bool wasActive = midiStateCable == &cable && AudioEngine::audioSampleTimer <= midiStateUntil;
	refreshPanels = true;
	midiStateCable = &cable;
	midiStateUntil = AudioEngine::audioSampleTimer + 2 * kSampleRate;
	if (data[2] == 0 || !wasActive) {
		featuresSent = false; // A new page (or a reload) learns the feature level again
		lastLockLen = 0;      // And the lock state
	}
	if (data[2] == 0) {
		setLock(false, 0, 0); // A new page starts in MIRROR
		mixerOn = false;      // with the mixer closed
		lockDropped = false;
	}
	// Mode 0, or a keepalive that starts a new subscription, sends everything
	sendStateIfChanged(data[2] == 0 || !wasActive);
}

/// The engine panel alone, every kPanelPollMs while one is showing: a few dozen param reads, sent only when one moved
void HIDSysex::sendPanelIfChanged() {
	if (midiStateCable == nullptr || AudioEngine::audioSampleTimer > midiStateUntil || currentSong == nullptr
	    || sdRoutineLock || browserIsOpen()) {
		return; // The full state pass starts it again when it's safe
	}
	mixerOn = mixerOn && AudioEngine::audioSampleTimer <= mixerUntil;
	static uint8_t mixerPoll = 0;
	if (mixerOn && ++mixerPoll >= kMixerPolls) {
		mixerPoll = 0;
		sendMixer();
	}
	if (midiStateCable->sendBufferSpace() >= 360) {
		uint8_t panel[sizeof(lastPanel)];
		const int32_t panelLen = buildPanel(panel);
		sendIfChanged(kPanelHeader, panel, panelLen, lastPanel, lastPanelLen, false, 0);
		if (panel[1] == 3) {
			sendWaveExtras(false);
		}
		// The sound's settings: every third poll (a hundred reads), sent only when one moved
		static uint8_t soundPoll = 0;
		bool soundOpen = lastSoundLen > 2;
		if (++soundPoll >= 3 && midiStateCable->sendBufferSpace() >= 360) {
			soundPoll = 0;
			uint8_t soundBody[sizeof(lastSound)];
			const int32_t soundLen = buildSound(soundBody);
			sendIfChanged(kSoundHeader, soundBody, soundLen, lastSound, lastSoundLen, false, 0);
			soundOpen = soundBody[1] != 0;
		}
		static uint8_t goldPoll = 0;
		if (goldIsMidi && ++goldPoll >= 3 && midiStateCable->sendBufferSpace() >= kGoldBodyMax + 16) {
			goldPoll = 0;
			uint8_t gold[kGoldBodyMax];
			const int32_t goldLen = buildGold(gold);
			sendIfChanged(kGoldHeader, gold, goldLen, lastGold, lastGoldLen, false, 0);
		}
		if (panel[1] == 0 && !soundOpen && !mixerOn && !goldIsMidi) {
			return; // Closed
		}
	}
	uiTimerManager.setTimer(TimerName::COMPANION_PANEL, kPanelPollMs);
}

bool HIDSysex::glassConnected() {
	return midiStateCable != nullptr && AudioEngine::audioSampleTimer <= midiStateUntil && currentSong != nullptr;
}

PLACE_SDRAM_TEXT bool HIDSysex::toggleGlassMixer() {
	const bool open = !(mixerOn && AudioEngine::audioSampleTimer <= mixerUntil);
	pendingShowMixer = open ? 1 : 0;
	sendStateIfChanged(false);
	return open;
}

void HIDSysex::sendStateIfChanged(bool force) {
	if (midiStateCable == nullptr || AudioEngine::audioSampleTimer > midiStateUntil || currentSong == nullptr) {
		return;
	}
	// Room for a burst (sendBufferSpace() counts bytes; each message also checks it has room for all of itself)
	if (midiStateCable->sendBufferSpace() < 400) {
		uiTimerManager.setTimer(TimerName::SYSEX_DISPLAY, 100);
		return;
	}

	// Every redraw lands here, and building the state reads every clip, row and the browser. Do it at most every
	// 25 ms (40 a second, plenty for a screen), leaving the time to the audio; a timer sends whatever changed since.
	static uint32_t lastBuildTime = 0;
	constexpr uint32_t kMinBuildGap = kSampleRate / 40;
	const uint32_t sinceBuild = AudioEngine::audioSampleTimer - lastBuildTime;
	if (!force && sinceBuild < kMinBuildGap) {
		uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 1 + (kMinBuildGap - sinceBuild) * 1000 / kSampleRate);
		return;
	}
	lastBuildTime = AudioEngine::audioSampleTimer;

	uint8_t body[96];
	const int32_t len = buildState(body);
	if (force || len != lastStateLen || memcmp(body, lastState, len) != 0) {
		if (sendFramed(*midiStateCable, kStateHeader, true, body, len)) {
			memcpy(lastState, body, len);
			lastStateLen = len;
		}
	}

	// The feature level: once per subscription (requestState clears it), and again next time round if there wasn't room
	if (!featuresSent) {
		const uint8_t features[5] = {kStateVersion, kFeatureLevel, kBribesVersion[0], kBribesVersion[1],
		                             kBribesVersion[2]};
		featuresSent = sendFramed(*midiStateCable, kFeaturesHeader, false, features, sizeof(features));
	}

	if (pendingShowMixer >= 0) {
		const uint8_t show[2] = {kStateVersion, static_cast<uint8_t>(pendingShowMixer)};
		if (sendFramed(*midiStateCable, kShowMixerHeader, false, show, 2)) {
			pendingShowMixer = -1;
		}
		else {
			uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 40);
		}
	}

	// LOCK: on every subscription and when it changes (a dropped lock is reported once)
	uint8_t lock[sizeof(lastLock)];
	const int32_t lockLen = buildLock(lock);
	if (force || lockLen != lastLockLen || memcmp(lock, lastLock, lockLen) != 0) {
		if (sendFramed(*midiStateCable, kLockHeader, false, lock, lockLen)) {
			memcpy(lastLock, lock, lockLen);
			lastLockLen = lockLen;
			lockDropped = false;
		}
	}

	uint8_t rows[kStateMaxRows + 2];
	const int32_t rowsLen = buildRows(rows);
	if (rowsLen > 0 && (force || rowsLen != lastRowsLen || memcmp(rows, lastRows, rowsLen) != 0)) {
		if (sendFramed(*midiStateCable, kRowsHeader, false, rows, rowsLen)) {
			memcpy(lastRows, rows, rowsLen);
			lastRowsLen = rowsLen;
		}
	}
	else {
		lastRowsLen = rowsLen;
	}

	uint8_t text[sizeof(lastText)];
	const int32_t textLen = buildText(text);
	if (force || textLen != lastTextLen || memcmp(text, lastText, textLen) != 0) {
		if (sendFramed(*midiStateCable, kTextHeader, false, text, textLen)) {
			memcpy(lastText, text, textLen);
			lastTextLen = textLen;
		}
	}

	if (force) {
		pickerKeyMenu = nullptr; // Rebuild and resend whatever is open
	}
	// Once a second (each keepalive) the picker goes again, open or closed, so one that was missed (a full buffer,
	// a redraw that didn't come) shows up without reloading the page
	const bool refresh = refreshPanels;
	refreshPanels = false;
	if (updatePicker() || ((force || refresh) && pickerBodyLen > 0)) {
		if (!sendFramed(*midiStateCable, kPickerHeader, false, pickerBody, pickerBodyLen)) {
			refreshPanels = true; // Try again next time round
			uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 40);
		}
	}

	// The open menu, a level at a time (each up to about 1300 bytes)
	if (!sendMenu(*midiStateCable, force)) {
		uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 40);
	}

	// The browser window is up to about 1300 bytes: wait for room (only when there is one, so knobs and panels aren't
	// held back 100 ms behind a busy buffer for a window that isn't open)
	if ((browserIsOpen() || browserWasOpen) && midiStateCable->sendBufferSpace() < 1350) {
		uiTimerManager.setTimer(TimerName::SYSEX_DISPLAY, 100);
		return;
	}
	if (force) {
		browserKeyCount = -1; // Resend the whole window
	}
	const int32_t browserSend = updateBrowser();
	if (browserSend == 1) {
		if (!sendFramed(*midiStateCable, kBrowserHeader, false, browserBody, browserBodyLen)) {
			browserKeyCount = -1; // Build and send it again next time round
			uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 40);
		}
	}
	else if (browserSend == 2) {
		uint8_t sel[3] = {kStateVersion,
		                  static_cast<uint8_t>((browserKeySelected < 0 ? 0x3FFF : browserKeySelected) >> 7 & 0x7F),
		                  static_cast<uint8_t>((browserKeySelected < 0 ? 0x3FFF : browserKeySelected) & 0x7F)};
		if (!sendFramed(*midiStateCable, kBrowserSelHeader, false, sel, 3)) {
			browserKeySelected = -2;
			uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 40);
		}
	}

	// Knobs, transport, song and arranger. Polled while playing or in a song view, as they change without redraws.
	const bool pollSong = sendSongAndKnobs(force);

	// Waveform: the biggest message (about 460 bytes). Polled from a timer while open, as scrolling and the playhead
	// don't always redraw the display.
	const WaveView view = currentWaveView();
	if (view.kind != 0 || pollSong) {
		uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 40);
	}
	if (view.kind == 0 && !waveWasOpen) {
		return;
	}
	if (midiStateCable->sendBufferSpace() < 250) {
		uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 60);
		return;
	}
	if (force) {
		lastWaveLen = 0;
		lastPlayhead = -2;
	}
	const int32_t waveSend = updateWave(view);
	const bool changed = waveBodyLen != lastWaveLen || memcmp(waveBody, lastWave, waveBodyLen) != 0;
	// While columns are still loading, send at most every 150 ms
	const bool due = waveSend == 1 || AudioEngine::audioSampleTimer - waveLastSendTime > kSampleRate * 3 / 20;
	if (waveSend != 0 && changed && due) {
		if (sendFramed(*midiStateCable, kWaveHeader, false, waveBody, waveBodyLen)) {
			memcpy(lastWave, waveBody, waveBodyLen);
			lastWaveLen = waveBodyLen;
			waveLastSendTime = AudioEngine::audioSampleTimer;
		}
	}
	if (view.kind != 0) {
		// DIAG body: version, then the line (up to 120 characters)
		char diag[sizeof(lastDiag)];
		buildDiag(view, diag, sizeof(diag));
		if (strcmp(diag, lastDiag) != 0) {
			uint8_t body[2 + 121];
			body[0] = kStateVersion;
			const int32_t n = std::min<int32_t>(strlen(diag), 120);
			body[1] = n;
			for (int32_t c = 0; c < n; c++) {
				body[2 + c] = diag[c] & 0x7F;
			}
			if (sendFramed(*midiStateCable, kDiagHeader, false, body, 2 + n)) {
				strncpy(lastDiag, diag, sizeof(lastDiag) - 1);
			}
		}
	}
	if (view.kind != 0) {
		// PLAYHEAD body: version, count, then each playhead's column (2 bytes): the clip's, or each voice's
		const int64_t subZoom = std::max<int64_t>(1, view.xZoom / kWaveSub);
		uint8_t body[2 + 2 * 5];
		int32_t n = 0;
		body[0] = kStateVersion;
		if (view.playhead >= 0) {
			putCol(body + 2 + 2 * n++, waveCol(view.playhead, view.xScroll, subZoom));
		}
		for (int32_t h = 0; h < view.numVoiceHeads && n < 5; h++) {
			putCol(body + 2 + 2 * n++, waveCol(view.voiceHeads[h], view.xScroll, subZoom));
		}
		body[1] = n;
		uint32_t key = n;
		for (int32_t b = 2; b < 2 + 2 * n; b++) {
			key = key * 131 + body[b];
		}
		const int32_t head = static_cast<int32_t>(key & 0x7FFFFFFF);
		if (head != lastPlayhead) {
			if (sendFramed(*midiStateCable, kPlayheadHeader, false, body, 2 + 2 * n)) {
				lastPlayhead = head;
			}
		}
	}
}

void HIDSysex::sysexReceived(MIDICable& cable, uint8_t* data, int32_t len) {
	if (len < 3) {
		return;
	}
	// first three bytes are already used, next is command
	switch (data[1]) {
	case 0:
		requestOLEDDisplay(cable, data, len);
		break;

	case 1:
		request7SegDisplay(cable, data, len);
		break;

	case 2:
		readBlock(cable);
		break;

	case 3:
		requestState(cable, data, len);
		break;

	default:
		break;
	}
}

void HIDSysex::requestOLEDDisplay(MIDICable& cable, uint8_t* data, int32_t len) {
	//	if (data[4] == 0 or data[4] == 1) {
	if (data[2] == 0 or data[2] == 1) {
		// sendOLEDData(device, (data[4] == 1)); // Adjustting by -2 to correct for payload offset.
		sendOLEDData(cable, (data[2] == 1));
	}
	// else if (data[4] == 2 || data[4] == 3) {
	else if (data[2] == 2 || data[2] == 3) {
		// bool force = (data[4] == 3);
		bool force = (data[2] == 3);
		// Glass back on the 7SEG view (or an older page): stop its OLED view
		deluge::hid::display::shadow_oled::stop();
		midiDisplayCable = &cable;
		// two seconds
		midiDisplayUntil = AudioEngine::audioSampleTimer + 2 * kSampleRate;
		if (display->haveOLED()) {
			if (force) {
				oledDeltaForce = true;
			}

			if (oledDeltaImage == nullptr) {
				oledDeltaImage = (uint8_t*)GeneralMemoryAllocator::get().allocMaxSpeed(
				    sizeof(uint8_t[OLED_MAIN_HEIGHT_PIXELS >> 3][OLED_MAIN_WIDTH_PIXELS]));
			}
		}
		sendDisplayIfChanged();
		if (force && display->have7SEG()) {
			send7SegData(cable);
		}
	}
	// Bribes: Glass's OLED view without swapping. On a 7SEG unit the 7SEG keeps running and a shadow OLED render is
	// mirrored; on an OLED unit this is the normal OLED mirror. Sent as the keepalive while the view is open.
	else if (data[2] == 5) {
		const bool wasActive = deluge::hid::display::shadow_oled::active();
		deluge::hid::display::shadow_oled::keepAlive();
		midiDisplayCable = &cable;
		midiDisplayUntil = AudioEngine::audioSampleTimer + 2 * kSampleRate;
		const bool oledView = display->haveOLED() || deluge::hid::display::shadow_oled::active();
		if (oledView) {
			if (oledDeltaImage == nullptr) {
				oledDeltaImage = (uint8_t*)GeneralMemoryAllocator::get().allocMaxSpeed(
				    sizeof(uint8_t[OLED_MAIN_HEIGHT_PIXELS >> 3][OLED_MAIN_WIDTH_PIXELS]));
			}
			if (!wasActive) {
				oledDeltaForce = true;
			}
		}
		if (!oledView || display->haveOLED()) {
			sendDisplayIfChanged();
		}
		else if (!wasActive) {
			renderUIsForOled(); // first frame of the view straight away
		}
	}
	// else if (data[4] == 4) { // SWAP
	else if (data[2] == 4) { // SWAP
		deluge::hid::display::swapDisplayType();
		oledDeltaForce = true;
	}
}

void HIDSysex::sendDisplayIfChanged() {
	// NB: timer is only used for throttling, under good conditions sending
	// is driven by the display subsystem only
	uiTimerManager.unsetTimer(TimerName::SYSEX_DISPLAY);
	const bool shadowRender = deluge::hid::display::shadow_oled::inRender();
	// Every redraw passes through here, so this is where the companion screen hears about changes. Not from inside
	// a Glass OLED view render: there `display` is the shadow, and the state comes from the 7SEG's own redraws.
	if (!shadowRender) {
		sendStateIfChanged();
	}
	if (midiDisplayCable == nullptr || AudioEngine::audioSampleTimer > midiDisplayUntil) {
		return;
	}
	// not exact, but if more than half than the serial buffer is still full,
	// we need to slow down a little. (USB buffer is larger and should be consumed much quicker)
	if (midiDisplayCable->sendBufferSpace() < 512) {
		uiTimerManager.setTimer(TimerName::SYSEX_DISPLAY, 100);
		return;
	}

	const bool shadowView = shadowRender || deluge::hid::display::shadow_oled::active();
	if ((display->haveOLED() || shadowView) && oledDeltaImage != nullptr
	    && deluge::hid::display::OLED::oledCurrentImage != nullptr) {
		sendOLEDDataDelta(*midiDisplayCable, false);
	}
	if (display->have7SEG() && !shadowView) {
		send7SegData(*midiDisplayCable);
	}
}

void HIDSysex::sendOLEDData(MIDICable& cable, bool rle) {
	if (display->haveOLED()) {
		const int32_t data_size = 768;
		const int32_t max_packed_size = 922;
		// 		uint8_t reply_hdr[5] = {0xf0, 0x7d, 0x02, 0x40, rle ? 0x01_u8 : 0x00_u8};
		uint8_t reply_hdr[8] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x40, rle ? 0x01_u8 : 0x00_u8};
		uint8_t* reply = midiEngine.sysex_fmt_buffer;
		// 		memcpy(reply, reply_hdr, 5);
		memcpy(reply, reply_hdr, 8); //
		                             //		reply[5] = 0; // nominally 32*data[5] is start pos for a delta
		reply[8] = 0;                // nominally 32*data[8] is start pos for a delta //

		int32_t packed;
		if (rle) {
			packed =
			    //				pack_8to7_rle(reply + 6, max_packed_size,
			    // deluge::hid::display::OLED::oledCurrentImage[0], data_size);
			    pack_8to7_rle(reply + 9, max_packed_size, deluge::hid::display::OLED::oledCurrentImage[0], data_size);
		}
		else {
			//			packed = pack_8bit_to_7bit(reply + 6, max_packed_size,
			// deluge::hid::display::OLED::oledCurrentImage[0], 			                           data_size);
			packed = pack_8bit_to_7bit(reply + 9, max_packed_size, deluge::hid::display::OLED::oledCurrentImage[0],
			                           data_size); //
		}
		if (packed < 0) {
			display->popupTextTemporary("error: fail");
		}
		//		reply[6 + packed] = 0xf7; // end of transmission
		reply[9 + packed] = 0xf7;            // end of transmission
		                                     // 		device->sendSysex(reply, packed + 7); //
		cable.sendSysex(reply, packed + 10); //
	}
}

void HIDSysex::request7SegDisplay(MIDICable& cable, uint8_t* data, int32_t len) {
	if (data[2] == 0) { // was 4
		send7SegData(cable);
	}
}

void HIDSysex::send7SegData(MIDICable& cable) {
	if (display->have7SEG()) {
		// aschually 8 segments if you count the dot
		auto data = display->getLast();
		const int32_t packed_data_size = 5;
		//		uint8_t reply[12] = {0xf0, 0x7d, 0x02, 0x41, 0x00, 0x00};
		uint8_t reply[15] = {0xf0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x41, 0x00, 0x00};
		//  	pack_8bit_to_7bit(reply + 6, packed_data_size, data.data(), data.size());
		// int32_t pack_8bit_to_7bit(uint8_t* dst, int32_t dst_size, uint8_t* src, int32_t src_len);
		pack_8bit_to_7bit(reply + 9, packed_data_size, data.data(), data.size());
		//		reply[6 + packed_data_size] = 0xf7; // end of transmission
		reply[9 + packed_data_size] = 0xf7; // end of transmission
		                                    //		device->sendSysex(reply, packed_data_size + 7);
		cable.sendSysex(reply, packed_data_size + 10);
	}
}

void HIDSysex::sendOLEDDataDelta(MIDICable& cable, bool force) {
	const int32_t data_size = 768;
	const int32_t max_packed_size = 922;

	uint8_t* current = deluge::hid::display::OLED::oledCurrentImage[0];

	int32_t first_change = 9000;
	int32_t last_change = 0;
	int32_t* blkdata_new = (int32_t*)current;
	int32_t* blkdata_old = (int32_t*)oledDeltaImage;

	const int32_t word_size = data_size >> 2;

	if (force || oledDeltaForce) {
		first_change = 0;
		last_change = word_size - 1;
	}
	else {
		for (int32_t blk = 0; blk < word_size; blk++) {
			if (blkdata_new[blk] != blkdata_old[blk]) {
				if (first_change > blk) {
					first_change = blk;
				}
				last_change = blk;
			}
		}
	}

	if (first_change > word_size) {
		return;
	}

	int start = first_change / 2;
	int len = (last_change / 2) - start + 1;
	//	int8_t reply_hdr[5] = {0xf0, 0x7d, 0x02, 0x40, 0x02};
	uint8_t reply_hdr[8] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x40, 0x02};
	uint8_t* reply = midiEngine.sysex_fmt_buffer;
	memcpy(reply, reply_hdr, sizeof(reply_hdr));
	//	reply[5] = start;
	reply[sizeof(reply_hdr) + 0] = start;
	//  reply[6] = len;
	reply[sizeof(reply_hdr) + 1] = len;
	// 	int32_t packed = pack_8to7_rle(reply + 7, max_packed_size, current + 8 * start, 8 * len);
	int32_t packed = pack_8to7_rle(reply + 10, max_packed_size, current + 8 * start, 8 * len);
	if (packed <= 0) {
		return;
	}
	memcpy(oledDeltaImage + (8 * start), current + (8 * start), 8 * len);
	oledDeltaForce = false;
	// reply[7 + packed] = 0xf7; // end of transmission
	reply[10 + packed] = 0xf7; // end of transmission //
	// device->sendSysex(reply, packed + 8);
	cable.sendSysex(reply, packed + 11);
}

void HIDSysex::readBlock(MIDICable& cable) {
	const int32_t data_size = 768;
	const int32_t max_packed_size = 922;
	uint8_t reply_hdr[8] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x40, 0x00};
	uint8_t* reply = midiEngine.sysex_fmt_buffer;
	// 		memcpy(reply, reply_hdr, 5);
	memcpy(reply, reply_hdr, 8); //
	                             //		reply[5] = 0; // nominally 32*data[5] is start pos for a delta
	reply[8] = 0;                // nominally 32*data[8] is start pos for a delta //

	int32_t packed;

	//			packed = pack_8bit_to_7bit(reply + 6, max_packed_size,
	// deluge::hid::display::OLED::oledCurrentImage[0],
	uint8_t* srcBlock = (uint8_t*)smDeserializer.fileClusterBuffer; //  deluge::hid::display::OLED::oledCurrentImage[0];

	packed = pack_8bit_to_7bit(reply + 9, max_packed_size, srcBlock,
	                           data_size); //
	if (packed < 0) {
		display->popupTextTemporary("error: fail");
	}
	//		reply[6 + packed] = 0xf7; // end of transmission
	reply[9 + packed] = 0xf7;            // end of transmission
	                                     // 		device->sendSysex(reply, packed + 7); //
	cable.sendSysex(reply, packed + 10); //
}

void HIDSysex::companionCopyText(char* dest, std::string_view text, int16_t& stringIndex) {
	const size_t n = std::min<size_t>(text.size(), kTextMax);
	size_t i = 0;
	for (; i < n && text[i] != '\0'; i++) {
		dest[i] = text[i];
	}
	dest[i] = '\0';
	// Look it up now, while the recent lookups still say which string it was. The scan for storage only one string
	// uses costs more, so only while a companion screen is listening.
	const bool listening = midiStateCable != nullptr && AudioEngine::audioSampleTimer <= midiStateUntil;
	stringIndex = resolveString(text, listening);
}

void HIDSysex::companionNoteOledPopup(char const* text) {
	int16_t unused;
	companionCopyText(oledPopupText, text != nullptr ? text : "", unused);
}

namespace {
/// The tablet's browser action, from the UI timer. Returns true if it wants to run again.
bool runPendingBrowser() {
	if (pendingBrowser == 0) {
		return false;
	}
	if (sdRoutineLock) {
		return true; // Card routine running: try again after it
	}
	if (!browserIsOpen() || currentUIMode != UI_MODE_NONE) {
		pendingBrowser = 0;
		pendingButtonDown = false;
		return false;
	}
	if (pendingBrowser == 1) {
		// Step the select knob by the distance to the tapped item, only when it's in the loaded list and close
		const int32_t selectedLocal = Browser::getFileIndexSelected();
		const int32_t targetLocal = pendingBrowserItem - Browser::numFileItemsDeletedAtStart;
		pendingBrowser = 0;
		if (selectedLocal < 0 || targetLocal < 0 || targetLocal >= Browser::fileItems.getNumElements()) {
			return false;
		}
		const int32_t offset = targetLocal - selectedLocal;
		if (offset == 0 || offset > 127 || offset < -127) {
			return false;
		}
		getCurrentUI()->selectEncoderAction(static_cast<int8_t>(offset));
		return false;
	}
	// Press, then release on the next run, like a finger on the button
	const deluge::hid::Button button =
	    pendingBrowser == 2 ? deluge::hid::button::SELECT_ENC : deluge::hid::button::BACK;
	const ActionResult result = Buttons::buttonAction(button, !pendingButtonDown, sdRoutineLock);
	if (result == ActionResult::REMIND_ME_OUTSIDE_CARD_ROUTINE) {
		return true;
	}
	if (!pendingButtonDown) {
		pendingButtonDown = true;
		return true;
	}
	pendingButtonDown = false;
	pendingBrowser = 0;
	return false;
}
} // namespace

namespace {
/// Which panel the sound shows: as buildPanel decides
uint8_t panelKindOf(Sound* sound) {
	const uint8_t drumKind = drumPanelKind(sound);
	return isBrunoSound(sound) ? 1 : isBrophetSound(sound) ? 2 : drumKind != 0 ? drumKind : isWaveSound(sound) ? 3 : 0;
}

/// The param a panel control moves, as a gold knob would hold it (patched, or UNPATCHED_START + an unpatched one), or
/// -1; and its drum layout slot, or -1
int32_t panelControlParam(Sound* sound, uint8_t kind, int32_t id, int32_t& slot) {
	namespace ds = deluge::dsp::drum_synth;
	slot = -1;
	if (kind == 1) {
		switch (id) {
		case PANEL_LFO_RATE:
			return P::GLOBAL_LFO_FREQ_1;
		case PANEL_PWM:
			return ds::kDrumControlParams[DC::BRUNO_PW];
		case PANEL_SUB:
			return ds::kDrumControlParams[DC::BRUNO_SUB];
		case PANEL_NOISE:
			return ds::kDrumControlParams[DC::BRUNO_NOISE];
		case PANEL_SLOP:
			return ds::kDrumControlParams[DC::BRUNO_SLOP];
		case PANEL_VCF_FREQ:
			return P::LOCAL_LPF_FREQ;
		case PANEL_VCF_RES:
			return P::LOCAL_LPF_RESONANCE;
		case PANEL_LEVEL:
			return P::GLOBAL_VOLUME_POST_FX;
		case PANEL_DRIVE:
			return P::LOCAL_LPF_MORPH;
		case PANEL_DELAY_AMOUNT:
			return P::GLOBAL_DELAY_FEEDBACK;
		case PANEL_DELAY_RATE:
			return P::GLOBAL_DELAY_RATE;
		case PANEL_REVERB:
			return P::GLOBAL_REVERB_AMOUNT;
		case PANEL_CRUSH:
			return P::UNPATCHED_START + P::UNPATCHED_BITCRUSHING;
		case PANEL_DECI:
			return P::UNPATCHED_START + P::UNPATCHED_SAMPLE_RATE_REDUCTION;
		case PANEL_SATURATION:
			return P::UNPATCHED_START + P::UNPATCHED_SATURATION;
		case PANEL_DELAY_FEEDBACK:
			return P::UNPATCHED_START + P::UNPATCHED_DELAY_FEEDBACK;
		default:
			if (id >= PANEL_ENV_A && id <= PANEL_ENV_R) {
				return envParam(0, id - PANEL_ENV_A);
			}
			if (id >= PANEL_ENV2_A && id <= PANEL_ENV2_R) {
				return envParam(1, id - PANEL_ENV2_A);
			}
			return -1;
		}
	}
	if (kind == 2) {
		if (id < 0 || id >= kNumBrophetPanel) {
			return -1;
		}
		const BrophetControl& c = kBrophet[id];
		return c.kind == BKind::STANDARD    ? c.param
		       : c.kind == BKind::UNPATCHED ? P::UNPATCHED_START + c.param
		       : c.kind == BKind::CONTROL   ? ds::kDrumControlParams[c.param]
		                                    : -1;
	}
	if (kind == 3) {
		if (id < 0 || id >= kNumWavePanel) {
			return -1;
		}
		const WaveControl& c = kWave[id];
		return c.kind == WKind::STANDARD ? c.param : c.kind == WKind::UNPATCHED ? P::UNPATCHED_START + c.param : -1;
	}
	const DrumPanelControl c = drumPanelControl(sound, kind, id);
	if (c.kind == DKind::NONE || id < 0 || id >= drumPanelCount(kind)) {
		return -1;
	}
	slot = kind == 4   ? kTribeSlots[id]
	       : kind == 5 ? kCycSlots[id]
	       : kind == 6 ? (id < 16 ? id : -1)
	       : kind == 7 ? kGinSlots[id]
	       : kind == 8 ? kUltrakikSlots[id]
	       : kind == 9 ? (id < 11 ? kXiaSlots[id] : -1)
	                   : -1;
	switch (c.kind) {
	case DKind::SLOT:
	case DKind::LXR:
		return ds::kDrumControlParams[drumSlotOf(c)];
	case DKind::BS_SETTING: {
		// Its pad: osc 1's in column 4, osc 2's in column 5 (see bribersawShortcuts): SUB, SUB SHAPE, DENSITY, WIDTH
		constexpr int8_t kRow[4] = {2, 3, 0, 1};
		slot = (c.param >> 2) * kDisplayHeight + kRow[c.param & 3];
		return -1;
	}
	case DKind::CHIP_SETTING: {
		// The same pads (see chipShortcuts): MACRO, SPEED, MODEL, VOL STEPS
		constexpr int8_t kRow[4] = {2, 0, 1, 3};
		slot = (c.param >> 2) * kDisplayHeight + kRow[c.param & 3];
		return -1;
	}
	case DKind::BS_HALF:
	case DKind::STANDARD:
		return c.param;
	case DKind::DELAY_TIME:
		return P::GLOBAL_DELAY_RATE;
	case DKind::UNPATCHED:
		return P::UNPATCHED_START + c.param;
	case DKind::TRANSPOSE:
		return kind <= 10 ? P::LOCAL_PITCH_ADJUST : -1; // Custom 1, the tune knob, on a drum engine
	default:
		return -1;
	}
}

/// A panel control touched: the mod button whose gold knobs hold its param lights, so the knobs turn it; with
/// SHORTCUT on, its setting opens too, as SHIFT and its shortcut pad would
PLACE_SDRAM_TEXT void runPendingTouch() {
	const int32_t kind = pendingTouchKind;
	const int32_t id = pendingTouchId;
	const bool shortcut = pendingTouchShortcut;
	pendingTouchKind = -1;
	Sound* sound = nullptr;
	ParamManagerForTimeline* params = nullptr;
	if (browserIsOpen() || !currentSoundAndParams(sound, params) || panelKindOf(sound) != kind) {
		return; // The panel was for another sound
	}
	int32_t slot = -1;
	const int32_t param = panelControlParam(sound, kind, id, slot);
	if (param >= 0 && view.activeModControllableModelStack.modControllable == static_cast<ModControllable*>(sound)) {
		uint8_t* mode = sound->getModKnobMode();
		for (int32_t button = 0; mode != nullptr && button < kNumModButtons; button++) {
			const ParamDescriptor upper = sound->modKnobs[button][1].paramDescriptor;
			const ParamDescriptor lower = sound->modKnobs[button][0].paramDescriptor;
			const bool holds = (upper.isJustAParam() && upper.getJustTheParam() == static_cast<uint32_t>(param))
			                   || (lower.isJustAParam() && lower.getJustTheParam() == static_cast<uint32_t>(param));
			if (holds) {
				if (*mode != button) {
					view.modButtonAction(button, true);
					view.modButtonAction(button, false);
				}
				break;
			}
		}
	}
	if (!shortcut || getRootUI() == nullptr) {
		return;
	}
	// Its pad: the drum layout slot's, or the pad whose patched param it is
	int32_t x = -1;
	int32_t y = 0;
	if (slot >= 0 && slot < 16) {
		x = 4 + slot / kDisplayHeight; // MOD1, then MOD2, bottom row up
		y = slot % kDisplayHeight;
	}
	else if (slot >= 16 && slot < 20) {
		x = 2; // ULTRAKIK's extras: OSC1, from its pulse width pad up
		y = 3 + slot - 16;
	}
	else if (param >= 0 && param < P::UNPATCHED_START && param != P::LOCAL_PITCH_ADJUST) {
		for (int32_t px = 0; px < kDisplayWidth && x < 0; px++) {
			for (int32_t py = 0; py < kDisplayHeight; py++) {
				if (drumShortcutParam(sound, px, py) == static_cast<uint32_t>(param)) {
					x = px;
					y = py;
					break;
				}
			}
		}
	}
	if (x >= 0) {
		pendingKnobX = x;
		pendingKnobY = y;
	}
}

/// The row keys: each press and release as its audition pad would make it, on the kit's active clip
void runPendingAuditions() {
	const int32_t count = numPendingAuditions;
	numPendingAuditions = 0;
	InstrumentClip* clip = currentKitClip();
	if (clip == nullptr) {
		return;
	}
	Kit* kit = static_cast<Kit*>(clip->output);
	auto* active = static_cast<InstrumentClip*>(kit->getActiveClip());
	if (active == nullptr) {
		return;
	}
	for (int32_t a = 0; a < count; a++) {
		const PanelAudition ev = pendingAuditions[a];
		if (ev.row >= clip->noteRows.getNumElements()) {
			continue;
		}
		Drum* drum = clip->noteRows.getElement(ev.row)->drum;
		if (drum == nullptr) {
			continue;
		}
		char memory[MODEL_STACK_MAX_SIZE];
		ModelStackWithTimelineCounter* modelStack =
		    setupModelStackWithSong(memory, currentSong)->addTimelineCounter(active);
		ModelStackWithNoteRow* withRow = active->getNoteRowForDrum(modelStack, drum);
		NoteRow* row = withRow->getNoteRowAllowNull();
		if (row == nullptr) {
			continue;
		}
		if (ev.on) {
			if (drum->type == DrumType::SOUND && !row->paramManager.containsAnyMainParamCollections()) {
				continue;
			}
			kit->beginAuditioningforDrum(withRow, drum, kit->defaultVelocity, zeroMPEValues);
		}
		else {
			kit->endAuditioningForDrum(withRow, drum);
		}
	}
}
} // namespace

namespace {
/// The tablet's other actions. Returns true if one wants to run again.
PLACE_SDRAM_TEXT bool runPendingActions() {
	if (sdRoutineLock) {
		return pendingMarkerType >= 0 || pendingKnobX >= 0 || pendingCommand >= 0 || pendingClip >= 0
		       || pendingOpenClip >= 0 || pendingOpenLane >= 0 || pendingSection >= 0 || pendingKitRow >= 0
		       || pendingUsbOutput >= 0 || pendingModButton >= 0 || pendingPanelMask != 0 || pendingBrophetMask != 0
		       || pendingWaveMask != 0 || numPendingKnobs != 0 || pendingGoldMask != 0 || pendingCcMask != 0
		       || pendingCcNames >= 0 || pendingDrumMask != 0 || pendingDrumRow >= 0 || numPendingAuditions != 0
		       || pendingTouchKind >= 0 || pendingSoundMask[0] != 0 || pendingSoundMask[1] != 0
		       || pendingOpenSetting >= 0 || pendingLock >= 0 || numPendingMixer != 0
		       || deluge::glass_buttons::pending();
	}
	bool again = false;
	if (pendingLock >= 0) {
		// First: moves sent after the lock tap were made on the locked sound
		if (!browserIsOpen()) {
			setLock(pendingLock == 1, pendingLockIndex, pendingLockRow);
			refreshPanels = true;
			HIDSysex::sendStateIfChanged(true); // Everything again, for the locked track (or the hardware's)
		}
		else {
			again = true; // A preset is loading: try again once it's done
		}
		if (!again) {
			pendingLock = -1;
		}
	}
	if (pendingDrumRow >= 0 && lockedOutput() != nullptr) {
		// Locked: the row is Glass's own choice, the hardware's selected row stays where it is
		InstrumentClip* clip = currentKitClip();
		if (clip != nullptr && !browserIsOpen() && pendingDrumRow < clip->noteRows.getNumElements()) {
			NoteRow* row = clip->noteRows.getElement(pendingDrumRow);
			if (row != nullptr && row->drum != nullptr && clip->output == lockOutput) {
				lockDrum = row->drum;
				refreshPanels = true;
				uiTimerManager.setTimer(TimerName::COMPANION_WAVE, 10); // Send the new row's state soon
			}
		}
		pendingDrumRow = -1;
	}
	if (pendingDrumRow >= 0) {
		// Before the moves: they were made for the row the tablet showed, so a row change first would put them on the
		// new one. Moves made after this tap arrive after it.
		InstrumentClip* clip = currentKitClip();
		if (clip != nullptr && getRootUI() == &instrumentClipView && !browserIsOpen()
		    && pendingDrumRow < clip->noteRows.getNumElements()) {
			NoteRow* row = clip->noteRows.getElement(pendingDrumRow);
			if (row != nullptr && row->drum != nullptr) {
				if (getCurrentUI() != getRootUI()) {
					getCurrentUI()->close(); // A menu open on the old row would go on editing it
				}
				instrumentClipView.setSelectedDrum(row->drum, true);
			}
		}
		pendingDrumRow = -1;
	}
	if (numPendingAuditions != 0) {
		runPendingAuditions();
	}
	if (pendingTouchKind >= 0) {
		runPendingTouch(); // Sets the shortcut pad below
	}
	if (pendingPanelMask != 0 || pendingBrophetMask != 0 || pendingWaveMask != 0 || pendingDrumMask != 0) {
		runPendingPanel();
	}
	if (pendingSoundMask[0] != 0 || pendingSoundMask[1] != 0) {
		runPendingSound();
	}
	if (pendingOpenSetting >= 0) {
		runPendingOpenSetting();
	}
	if (numPendingKnobs != 0) {
		runPendingKnobs();
	}
	if (pendingModButton >= 0) {
		if (glassIsHardware()) {
			view.modButtonAction(pendingModButton, true);
			view.modButtonAction(pendingModButton, false);
		}
		else {
			lockedModButton(pendingModButton); // The locked sound's own lit pair; the hardware's stays
		}
		pendingModButton = -1;
	}
	if (pendingCcMask != 0) {
		runPendingCc();
	}
	if (pendingCcNames >= 0) {
		sendCcNames();
	}
	if (pendingGoldMask != 0) {
		runPendingGold();
	}
	if (pendingMarkerType >= 0) {
		const int32_t type = pendingMarkerType;
		pendingMarkerType = -1;
		const WaveView v = currentWaveView();
		const int64_t subZoom = std::max<int64_t>(1, v.xZoom / kWaveSub);
		const int64_t pos = v.xScroll + (pendingMarkerFraction * subZoom * kWaveCols) / 16384;
		if (v.kind == 2 && type <= 3) {
			sampleMarkerEditor.companionMoveMarker(static_cast<MarkerType>(type), pos);
		}
		else if (v.kind == 4 && type == 6 && v.sample != nullptr) {
			// Start offset: the setting that starts the sample there, through the menu item as a knob turn would
			auto* item = static_cast<deluge::gui::menu_item::sample::StartOffset*>(soundEditor.getCurrentMenuItem());
			const int64_t length = static_cast<int64_t>(v.sample->lengthInSamples);
			const int64_t start = v.markerPos[0];
			const int64_t param = ((pos - start) << 30) / std::max<int64_t>(length, 1);
			const int32_t value = static_cast<int32_t>(
			    std::clamp<int64_t>(param >> 22, -deluge::gui::menu_item::sample::StartOffset::kResolution,
			                        deluge::gui::menu_item::sample::StartOffset::kResolution));
			item->companionSet(value);
		}
	}
	if (numPendingMixer != 0) {
		runPendingMixer();
	}
	if (pendingUsbOutput >= 0) {
		int32_t n = 0;
		for (Output* o = currentSong != nullptr ? currentSong->firstOutput : nullptr; o != nullptr; o = o->next, n++) {
			if (n == pendingUsbOutput) {
				// The same tracks the USB BUS menu offers: synths, kits and audio tracks
				if (o->type == OutputType::SYNTH || o->type == OutputType::KIT || o->type == OutputType::AUDIO) {
					o->setUSBBus(pendingUsbBus);
					if (getCurrentUI() == &soundEditor && soundEditor.getCurrentMenuItem() == &usbTrackBusMenu) {
						soundEditor.getCurrentMenuItem()->readValueAgain(); // USB BUS open on the Deluge shows it
					}
				}
				break;
			}
		}
		pendingUsbOutput = -1;
		HIDSysex::sendStateIfChanged(false);
	}
	if ((pendingKitRow >= 0 || pendingKnobX >= 0) && !glassIsHardware()) {
		// Locked on another sound: these open screens on the Deluge for the sound it edits, not the one Glass shows
		pendingKitRow = -1;
		pendingKnobX = -1;
	}
	if (pendingKitRow >= 0) {
		InstrumentClip* clip = currentKitClip();
		if (clip != nullptr && getRootUI() == &instrumentClipView && pendingKitRow < clip->noteRows.getNumElements()) {
			NoteRow* row = clip->noteRows.getElement(pendingKitRow);
			if (rowSample(row) != nullptr) {
				if (getCurrentUI() != getRootUI()) {
					// Leave whatever menu is open first, so the shortcut opens fresh for this row
					getCurrentUI()->close();
				}
				instrumentClipView.setSelectedDrum(row->drum, true);
				pendingKnobX = 0; // SAMPLE START pad, which opens the sample's markers
				pendingKnobY = 7;
			}
		}
		pendingKitRow = -1;
	}
	if (pendingKnobX >= 0 && !shortcutPadsReachSoundEditor()) {
		// A browser, the waveform editor's file view, a picker...: there SHIFT + pad isn't the sound editor's, so the
		// tablet's shortcut does nothing (it used to open the sound editor on top, changing the sound or oscillator
		// a sample browser underneath would then load into)
		pendingKnobX = -1;
	}
	if (pendingKnobX >= 0) {
		// As holding SHIFT and pressing the shortcut pad
		const int32_t x = pendingKnobX;
		const int32_t y = pendingKnobY;
		Buttons::buttonAction(deluge::hid::button::SHIFT, true, false);
		const ActionResult result = soundEditor.potentialShortcutPadAction(x, y, true);
		soundEditor.potentialShortcutPadAction(x, y, false);
		Buttons::ignoreCurrentShiftForSticky();
		Buttons::buttonAction(deluge::hid::button::SHIFT, false, false);
		if (result == ActionResult::REMIND_ME_OUTSIDE_CARD_ROUTINE) {
			again = true;
		}
		else {
			pendingKnobX = -1;
		}
	}
	if (pendingCommand >= 0) {
		switch (pendingCommand) {
		case 0:
			playbackHandler.playButtonPressed(kInternalButtonPressLatency);
			pendingCommand = -1;
			break;
		case 1:
			playbackHandler.recordButtonPressed();
			pendingCommand = -1;
			break;
		case 6: {
			// SONG: leave the clip (or the menu over it) for song view, or for the arranger if the clip was entered
			// from there, as the SONG button does. Nothing when already there (the button would then swap song view
			// and arranger), nor under a browser or picker.
			UI* root = getRootUI();
			UI* now = getCurrentUI();
			if (!pendingCommandDown
			    && (root == nullptr || root == &sessionView || root == &arrangerView
			        || (now != root && now != &soundEditor))) {
				pendingCommand = -1;
				break;
			}
			[[fallthrough]];
		}
		case 2:
		case 3: {
			// Press, then let go on the next run, like a finger on the button
			const deluge::hid::Button button = pendingCommand == 2   ? deluge::hid::button::SELECT_ENC
			                                   : pendingCommand == 3 ? deluge::hid::button::BACK
			                                                         : deluge::hid::button::SESSION_VIEW;
			const ActionResult result = Buttons::buttonAction(button, !pendingCommandDown, false);
			if (result == ActionResult::REMIND_ME_OUTSIDE_CARD_ROUTINE) {
				again = true;
			}
			else if (!pendingCommandDown) {
				pendingCommandDown = true;
				again = true;
			}
			else {
				pendingCommandDown = false;
				pendingCommand = -1;
			}
			break;
		}
		case 4:
		case 5:
			if (getCurrentUI() != nullptr) {
				getCurrentUI()->selectEncoderAction(pendingCommand == 4 ? -1 : 1);
			}
			pendingCommand = -1;
			break;
		default:
			pendingCommand = -1;
			break;
		}
	}
	if (deluge::glass_buttons::pending() && deluge::glass_buttons::run()) {
		again = true;
	}
	if (pendingClip >= 0) {
		if (pendingClip < currentSong->sessionClips.getNumElements()) {
			session.toggleClipStatus(currentSong->sessionClips.getClipAtIndex(pendingClip), nullptr, false,
			                         kInternalButtonPressLatency);
			uiNeedsRendering(getCurrentUI(), 0xFFFFFFFF, 0xFFFFFFFF);
		}
		pendingClip = -1;
	}
	if (pendingOpenClip >= 0) {
		// As a short press on the clip's pads in song view. Not while recording to the arranger (the pads refuse too).
		if (getRootUI() == &sessionView && getCurrentUI() == &sessionView && currentUIMode == UI_MODE_NONE
		    && playbackHandler.recording != RecordingMode::ARRANGEMENT
		    && pendingOpenClip < currentSong->sessionClips.getNumElements()) {
			sessionView.transitionToViewForClip(currentSong->sessionClips.getClipAtIndex(pendingOpenClip));
		}
		pendingOpenClip = -1;
	}
	if (pendingOpenLane >= 0) {
		// As a short press on that clip instance in the arranger. The instance is found as ARRANGER counted it: the
		// track's n-th instance touching the window.
		if (getRootUI() == &arrangerView && getCurrentUI() == &arrangerView && currentUIMode == UI_MODE_NONE
		    && playbackHandler.recording != RecordingMode::ARRANGEMENT) {
			Output* o = currentSong->firstOutput;
			for (int32_t n = 0; o != nullptr && n < pendingOpenLane; n++) {
				o = o->next;
			}
			if (o != nullptr) {
				int64_t start;
				int64_t width;
				arrangerWindow(start, width);
				int32_t seen = 0;
				for (int32_t k = 0; k < o->clipInstances.getNumElements(); k++) {
					ClipInstance* instance = o->clipInstances.getElement(k);
					const int64_t a = instance->pos;
					if (a + instance->length <= start || a >= start + width) {
						continue;
					}
					if (seen++ == pendingOpenInstance) {
						arrangerView.openClipInstance(o, instance);
						break;
					}
				}
			}
		}
		pendingOpenLane = -1;
	}
	if (pendingSection >= 0) {
		if (pendingSection < kMaxNumSections) {
			session.armSection(pendingSection, kInternalButtonPressLatency);
			uiNeedsRendering(getCurrentUI(), 0xFFFFFFFF, 0xFFFFFFFF);
		}
		pendingSection = -1;
	}
	return again;
}
} // namespace

void HIDSysex::runPendingPick() {
	const bool again = runPendingActions();
	const bool menuAgain = runPendingMenu();
	if (runPendingBrowser() || again || menuAgain) {
		uiTimerManager.setTimer(TimerName::COMPANION_PICK, 20);
		return;
	}
	const int32_t pick = pendingPick;
	if (pick < 0) {
		return;
	}
	deluge::gui::ContextMenu* menu = openPicker();
	if (menu == nullptr || pick >= static_cast<int32_t>(menu->getOptions().size())) {
		pendingPick = -1;
		return;
	}
	const int32_t oldOption = menu->currentOption;
	menu->currentOption = pick;
	if (!menu->isCurrentOptionAvailable()) {
		menu->currentOption = oldOption;
		pendingPick = -1;
		return;
	}
	const ActionResult result = menu->buttonAction(deluge::hid::button::SELECT_ENC, true, sdRoutineLock);
	if (result == ActionResult::REMIND_ME_OUTSIDE_CARD_ROUTINE) {
		uiTimerManager.setTimer(TimerName::COMPANION_PICK, 20); // Try again once the card routine is done
		return;
	}
	pendingPick = -1;
}
