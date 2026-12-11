// Manual Transmission Scaleform HUD (AS3, embedded DejaVu Sans Bold, 60 FPS).
//
// 100% GPU-safe Scaleform design matching VIper's proven Menu.hx primitives:
//   - ONLY axis-aligned filled drawRect quads (ZERO drawRoundRect, ZERO lineStyle / hairlines)
//   - ZERO graphics.clear() or mesh re-tessellation after construction (RPM bar animates via
//     scaleX, alpha crossfades, and x positioning; status badges toggle pre-built Shapes via .visible)
//   - TextField color updates use .textColor (never setTextFormat in a loop)
//   - 60+ FPS frame-rate-independent exponential smoothing in ENTER_FRAME for silky needle/bar glide
//   - Resolution-aware bottom-right placement via root.setLayout(uiW, uiH)
//
// Build: ./build.sh (needs Haxe 4 + python3); outputs tachometer.gfx.

import flash.Lib;
import flash.display.Shape;
import flash.display.Sprite;
import flash.events.Event;
import flash.text.Font;
import flash.text.TextField;
import flash.text.TextFormat;
import flash.text.TextFormatAlign;

@:font("../../../../crates/viper/menu/DejaVuSans-Bold.ttf", " -~")
class HudFont extends Font {}

class TachometerHud extends Sprite {
	static inline var CARD_W = 310.0;
	static inline var CARD_H = 128.0;
	static inline var MARGIN_R = 54.0;
	static inline var MARGIN_B = 54.0;

	static inline var BAR_X = 16.0;
	static inline var BAR_Y = 98.0;
	static inline var BAR_W = 278.0;
	static inline var BAR_H = 14.0;

	// Display-frame smoothing rates (fast attack on rev-up, smooth decay on rev-down).
	static inline var SMOOTH_ATTACK_K = 32.0;
	static inline var SMOOTH_DECAY_K = 20.0;

	var font:String;
	var panel:Sprite;
	// The gear readout: one field per label length, built once with a fixed size (v0.4.17). Never
	// read `defaultTextFormat` after construction: the game's Scaleform dereferences null in that
	// getter (0.4.15 resized the field through it on the first gear change and crashed the game).
	// Only `.text`, `.textColor` and `.visible` change at run time.
	var gearText:TextField;
	var gearFields:Array<TextField>;
	var gearSlot:Int = 0;
	static var GEAR_SIZES:Array<Int> = [62, 46, 34];
	var speedText:TextField;
	var unitText:TextField;
	var rpmText:TextField;
	var badgeText:TextField;

	// Pre-built RPM bar layers (animated via scaleX + alpha + x + visible only; zero re-tessellation).
	var barBase:Shape;
	var barAmber:Shape;
	var barRed:Shape;
	var barRedBright:Shape;
	var barTip:Shape;
	var barGlow:Shape;

	// Pre-built status badge backgrounds (toggled via visible only).
	var badgeMt:Shape;
	var badgeClutch:Shape;
	var badgeStall:Shape;
	var badgeGrind:Shape;

	var targetRpmRatio:Float = 0.0;
	var displayRpmRatio:Float = 0.0;
	var snapNextFrame:Bool = true;
	var lastFrameMs:Int = 0;

	var lastRedline:Bool = false;
	var lastGearColor:Int = 0xFFFFFF;
	var lastGearStr:String = "N";
	var lastSpeedStr:String = "0";
	var lastUnitStr:String = "MPH";
	var lastRpmStr:String = "900 RPM";
	var lastStatus:Int = 0;
	var flashTick:Int = 0;

	public function new() {
		super();
		Font.registerFont(HudFont);
		font = new HudFont().fontName;

		panel = new Sprite();
		panel.visible = false;
		addChild(panel);
		setLayout(1920.0, 1080.0);

		// Static card backdrop + crisp 1px fill borders + divider + RPM track (drawRect only, no lineStyle).
		var bg = new Shape();
		fillRect(bg, 0, 0, CARD_W, CARD_H, 0x0B0D12, 0.82);
		// Subtle 1px outer border
		fillRect(bg, 0, 0, CARD_W, 1, 0xFFFFFF, 0.18);
		fillRect(bg, 0, CARD_H - 1, CARD_W, 1, 0xFFFFFF, 0.18);
		fillRect(bg, 0, 1, 1, CARD_H - 2, 0xFFFFFF, 0.18);
		fillRect(bg, CARD_W - 1, 1, 1, CARD_H - 2, 0xFFFFFF, 0.18);
		// Top accent strip
		fillRect(bg, 1, 1, CARD_W - 2, 2, 0x38BDF8, 0.45);
		// Vertical separator between gear readout and speed/status
		fillRect(bg, 96, 16, 1, 70, 0xFFFFFF, 0.16);
		// RPM track background
		fillRect(bg, BAR_X, BAR_Y, BAR_W, BAR_H, 0xFFFFFF, 0.12);
		// Redline zone marker (last 14%)
		var redStart = BAR_X + BAR_W * 0.86;
		fillRect(bg, redStart, BAR_Y, BAR_W * 0.14, BAR_H, 0xFF3030, 0.28);
		// Crisp redline threshold tick
		fillRect(bg, redStart, BAR_Y - 2, 1.5, BAR_H + 4, 0xFF4B4B, 0.85);
		panel.addChild(bg);

		// Pre-built redline glow behind the bar
		barGlow = new Shape();
		fillRect(barGlow, BAR_X - 2, BAR_Y - 2, BAR_W + 4, BAR_H + 4, 0xFF2E2E, 0.28);
		barGlow.visible = false;
		panel.addChild(barGlow);

		// Pre-built continuous RPM fill layers positioned at (BAR_X, BAR_Y) so scaleX grows cleanly rightward
		// with smooth alpha crossfading from cool white-cyan -> warm amber -> redline.
		barBase = makeBarLayer(0xE8F4FD, 0.96);
		barAmber = makeBarLayer(0xFFB020, 0.98);
		barRed = makeBarLayer(0xFF3838, 0.98);
		barRedBright = makeBarLayer(0xFF1E1E, 1.0);
		panel.addChild(barBase);
		panel.addChild(barAmber);
		panel.addChild(barRed);
		panel.addChild(barRedBright);

		// Subtle tick marks overlaid on top of the RPM bar
		var ticks = new Shape();
		for (i in 1...8) {
			var tx = BAR_X + (BAR_W * i / 8.0);
			fillRect(ticks, tx, BAR_Y, 1, BAR_H, 0x0B0D12, 0.45);
		}
		panel.addChild(ticks);

		// Crisp 2px leading-edge peak cursor moving smoothly 1 sub-pixel at a time
		barTip = new Shape();
		fillRect(barTip, 0, 0, 2, BAR_H, 0xFFFFFF, 0.95);
		barTip.x = BAR_X;
		barTip.y = BAR_Y;
		barTip.visible = false;
		panel.addChild(barTip);

		// Large bold Gear readout: 62 for "4", 46 for "L4" / "4+", 34 for "H4+" (range / splitter).
		gearFields = [];
		for (size in GEAR_SIZES) {
			var t = makeText(size, 0xFFFFFF, TextFormatAlign.CENTER);
			t.x = 6;
			t.y = 12 + (62 - size) * 0.6;
			t.width = 86;
			t.height = 76;
			t.text = "N";
			t.visible = gearFields.length == 0;
			panel.addChild(t);
			gearFields.push(t);
		}
		gearText = gearFields[0];

		// Speed numeric readout
		speedText = makeText(40, 0xFFFFFF, TextFormatAlign.RIGHT);
		speedText.x = 104;
		speedText.y = 14;
		speedText.width = 120;
		speedText.height = 50;
		speedText.text = "0";
		panel.addChild(speedText);

		// Speed unit label (MPH / KM/H)
		unitText = makeText(15, 0x9AA4B2, TextFormatAlign.LEFT);
		unitText.x = 228;
		unitText.y = 35;
		unitText.width = 68;
		unitText.height = 24;
		unitText.text = "MPH";
		panel.addChild(unitText);

		// RPM numeric readout
		rpmText = makeText(14, 0xA8B3C4, TextFormatAlign.LEFT);
		rpmText.x = 110;
		rpmText.y = 66;
		rpmText.width = 110;
		rpmText.height = 22;
		rpmText.text = "900 RPM";
		panel.addChild(rpmText);

		// Pre-built status badge backgrounds (MT / CLUTCH / STALL / GRIND)
		badgeMt = makeBadgeLayer(0xE2E8F0);
		badgeClutch = makeBadgeLayer(0x38BDF8);
		badgeStall = makeBadgeLayer(0xFF3B3B);
		badgeGrind = makeBadgeLayer(0xF59E0B);
		panel.addChild(badgeMt);
		panel.addChild(badgeClutch);
		panel.addChild(badgeStall);
		panel.addChild(badgeGrind);

		badgeText = makeText(12, 0x0B0D12, TextFormatAlign.CENTER);
		badgeText.x = 216;
		badgeText.y = 66;
		badgeText.width = 78;
		badgeText.height = 20;
		badgeText.text = "MT";
		panel.addChild(badgeText);

		lastStatus = -1;
		applyStatus(0);
		applyRpmBar(0.0, false);
		lastFrameMs = Lib.getTimer();
		addEventListener(Event.ENTER_FRAME, onFrame);
	}

	static function fillRect(s:Shape, x:Float, y:Float, w:Float, h:Float, color:Int, alpha:Float) {
		s.graphics.beginFill(color, alpha);
		s.graphics.drawRect(x, y, w, h);
		s.graphics.endFill();
	}

	static inline function clamp01(v:Float):Float {
		return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);
	}

	static inline function smoothstep(edge0:Float, edge1:Float, x:Float):Float {
		var t = clamp01((x - edge0) / (edge1 - edge0));
		return t * t * (3.0 - 2.0 * t);
	}

	function makeBarLayer(color:Int, alpha:Float):Shape {
		var s = new Shape();
		fillRect(s, 0, 0, BAR_W, BAR_H, color, alpha);
		s.x = BAR_X;
		s.y = BAR_Y;
		s.scaleX = 0.0;
		s.visible = false;
		return s;
	}

	function makeBadgeLayer(color:Int):Shape {
		var s = new Shape();
		fillRect(s, 216, 65, 78, 20, color, 0.95);
		s.visible = false;
		return s;
	}

	function makeText(size:Int, color:Int, align:TextFormatAlign):TextField {
		var t = new TextField();
		t.embedFonts = true;
		t.selectable = false;
		t.defaultTextFormat = new TextFormat(font, size, color, null, null, null, null, null, align);
		return t;
	}

	static inline function gearSlotOf(gear:String):Int {
		return gear.length <= 1 ? 0 : (gear.length == 2 ? 1 : 2);
	}

	/**
	 * Shows `gear`. A label of another length moves to its own pre-built field (visibility only, no
	 * format change) and only when `canSwitch` (the home-thread `update`); the physics-thread
	 * `setLive` leaves such a label for the next `update`, a frame later.
	 */
	function setGear(gear:String, canSwitch:Bool) {
		if (gear == lastGearStr) return;
		var slot = gearSlotOf(gear);
		if (slot != gearSlot) {
			if (!canSwitch) return;
			var next = gearFields[slot];
			next.text = gear;
			next.textColor = lastGearColor;
			next.visible = true;
			gearText.visible = false;
			gearText = next;
			gearSlot = slot;
		} else {
			gearText.text = gear;
		}
		lastGearStr = gear;
	}

	function applyStatus(status:Int) {
		if (status == lastStatus) return;
		lastStatus = status;

		badgeMt.visible = (status != 1 && status != 2 && status != 3);
		badgeClutch.visible = (status == 1);
		badgeStall.visible = (status == 2);
		badgeGrind.visible = (status == 3);

		switch (status) {
			case 1:
				badgeText.text = "CLUTCH";
				badgeText.textColor = 0x07131E;
			case 2:
				badgeText.text = "STALL";
				badgeText.textColor = 0xFFFFFF;
			case 3:
				badgeText.text = "GRIND";
				badgeText.textColor = 0x1A1102;
			default:
				badgeText.text = "MT";
				badgeText.textColor = 0x0B0D12;
		}
	}

	function applyGearColor() {
		var gColor = 0xFFFFFF;
		if (lastStatus == 2) {
			gColor = 0xFF4444;
		} else if (lastGearStr == "N") {
			gColor = 0x38BDF8;
		} else if (lastGearStr == "R") {
			gColor = 0xFFB020;
		} else if (lastRedline) {
			gColor = 0xFF3838;
		}
		if (!lastRedline && gColor != lastGearColor) {
			lastGearColor = gColor;
			gearText.textColor = gColor;
		}
	}

	function applyRpmBar(ratio:Float, redlineFlash:Bool) {
		var r = clamp01(ratio);
		var showBar = r > 0.003;

		if (!showBar) {
			barBase.visible = false;
			barAmber.visible = false;
			barRed.visible = false;
			barRedBright.visible = false;
			barGlow.visible = false;
			barTip.visible = false;
			return;
		}

		// Smooth continuous color crossfade: cool white-cyan -> warm amber (0.64..0.78) -> red (0.78..0.86)
		// Aligned 1:1 with the visual redline zone marker and threshold tick at 0.86.
		var amberA = smoothstep(0.64, 0.78, r);
		var redA = smoothstep(0.78, 0.86, r);
		var isRedline = r >= 0.86 && lastStatus != 2;

		barBase.visible = true;
		barBase.scaleX = r;

		barAmber.visible = amberA > 0.01;
		if (barAmber.visible) {
			barAmber.scaleX = r;
			barAmber.alpha = amberA;
		}

		barRed.visible = redA > 0.01;
		if (barRed.visible) {
			barRed.scaleX = r;
			barRed.alpha = redA;
		}

		var flashBright = isRedline && redlineFlash;
		barRedBright.visible = flashBright;
		if (flashBright) {
			barRedBright.scaleX = r;
		}
		barGlow.visible = flashBright;

		// Leading-edge highlight cursor gliding smoothly at sub-pixel precision
		var tipX = BAR_X + r * BAR_W - 2.0;
		if (tipX < BAR_X) tipX = BAR_X;
		barTip.visible = true;
		barTip.x = tipX;
	}

	function onFrame(_:Event) {
		var nowMs = Lib.getTimer();
		var dtMs = nowMs - lastFrameMs;
		lastFrameMs = nowMs;

		if (!panel.visible) return;

		var dt = dtMs / 1000.0;
		if (snapNextFrame || !Math.isFinite(dt) || dt <= 0.0 || dt >= 0.25) {
			displayRpmRatio = targetRpmRatio;
			snapNextFrame = false;
		} else {
			var k = (targetRpmRatio >= displayRpmRatio) ? SMOOTH_ATTACK_K : SMOOTH_DECAY_K;
			var alpha = 1.0 - Math.exp(-dt * k);
			displayRpmRatio = clamp01(displayRpmRatio + (targetRpmRatio - displayRpmRatio) * alpha);
		}

		var flashOn = false;
		if (lastRedline) {
			flashTick = (flashTick + 1) & 0xFFFF;
			flashOn = ((flashTick >> 2) & 1) == 0;
			var targetCol = flashOn ? 0xFF3838 : 0xFFFFFF;
			if (lastGearColor != targetCol) {
				lastGearColor = targetCol;
				gearText.textColor = targetCol;
			}
		}

		applyRpmBar(displayRpmRatio, flashOn);
	}

	@:keep public function setLayout(uiW:Float, uiH:Float):Bool {
		if (!Math.isFinite(uiW) || !Math.isFinite(uiH) || uiW < 320.0 || uiH < 240.0) {
			uiW = 1920.0;
			uiH = 1080.0;
		}
		var s = uiH / 1080.0;
		if (s < 0.5) s = 0.5;
		if (s > 3.0) s = 3.0;
		panel.scaleX = s;
		panel.scaleY = s;
		panel.x = uiW - (CARD_W + MARGIN_R) * s;
		panel.y = uiH - (CARD_H + MARGIN_B) * s;
		return true;
	}

	/**
	 * Lightweight 60 Hz live update called from the physics hook:
	 *   gear: "R", "N", "1".."8" (also "L3", "H5", "4+", "H4+" with the range box / splitter)
	 *   rpmRatio: 0.0..1.0
	 *   rpmValue: integer RPM (e.g. 4200)
	 *   speed: integer speed (MPH or KM/H)
	 */
	@:keep public function setLive(gear:String, rpmRatio:Float, rpmValue:Int, speed:Int):Bool {
		return live(gear, rpmRatio, rpmValue, speed, false);
	}

	function live(gear:String, rpmRatio:Float, rpmValue:Int, speed:Int, canSwitch:Bool):Bool {
		if (gear == null) gear = "N";
		var r = Math.isFinite(rpmRatio) ? clamp01(rpmRatio) : 0.0;
		targetRpmRatio = r;
		lastRedline = r >= 0.86 && lastStatus != 2;

		setGear(gear, canSwitch);
		applyGearColor();

		var spdStr = Std.string(speed < 0 ? 0 : speed);
		if (spdStr != lastSpeedStr) {
			lastSpeedStr = spdStr;
			speedText.text = spdStr;
		}
		var rpmStr = Std.string(rpmValue < 0 ? 0 : rpmValue) + " RPM";
		if (rpmStr != lastRpmStr) {
			lastRpmStr = rpmStr;
			rpmText.text = rpmStr;
		}
		return true;
	}

	/**
	 * Full authoritative HUD readout update.
	 *   gear: "R", "N", "1".."8" (also "L3", "H5", "4+", "H4+" with the range box / splitter)
	 *   rpmRatio: 0.0..1.0
	 *   rpmValue: integer RPM (e.g. 4200)
	 *   speed: integer speed (MPH or KM/H)
	 *   unit: "MPH" or "KM/H"
	 *   status: 0 = MT, 1 = CLUTCH, 2 = STALL, 3 = GRIND
	 */
	@:keep public function update(gear:String, rpmRatio:Float, rpmValue:Int, speed:Int, unit:String, status:Int):Bool {
		if (unit == null) unit = "MPH";
		if (unit != lastUnitStr) {
			lastUnitStr = unit;
			unitText.text = unit;
		}
		applyStatus(status);
		live(gear, rpmRatio, rpmValue, speed, true);
		if (snapNextFrame) {
			displayRpmRatio = targetRpmRatio;
			snapNextFrame = false;
			applyRpmBar(displayRpmRatio, false);
		}
		return true;
	}

	/** The gear readout as shown (`"L3 46 v"`: text, font size, visible): a read-only check for tests. */
	@:keep public function shown():String {
		return gearText.text + " " + Std.string(GEAR_SIZES[gearSlot]) + (panel.visible && gearText.visible ? " v" : " h");
	}

	@:keep public function setVisible(on:Bool):Bool {
		if (on && !panel.visible) {
			snapNextFrame = true;
			lastFrameMs = Lib.getTimer();
		}
		panel.visible = on;
		return true;
	}
}

class Main {
	static function main() {
		var hud = new TachometerHud();
		var root:Dynamic = flash.Lib.current;
		root.addChild(hud);
		root.update = hud.update;
		root.setLive = hud.setLive;
		root.setVisible = hud.setVisible;
		root.setLayout = hud.setLayout;
		root.shown = hud.shown;
	}
}
