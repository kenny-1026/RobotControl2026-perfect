package frc.robot.subsystems;


import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.util.Color;

public class LightPollution extends SubsystemBase {
    enum PatternType {
        SOLID,
        SOLID_BLINK,
        RAINBOW,
        SCROLLING_RAINBOW,
        SCANNER
    }
    private AddressableLED led;
    private AddressableLEDBuffer buffer;
    private PatternType patternType = PatternType.SCROLLING_RAINBOW;
    private LEDPattern ledPattern;

    private int scanStart = 0;
    private int scanEnd = 0;
    private int beamWidth = 3;
    private int scanPos = 0;
    private int scanDir = 1;
    private Color scanColor = Color.kWhite;
    
    public LightPollution(int pwmPort, int length) {
        led = new AddressableLED(pwmPort);
        buffer = new AddressableLEDBuffer(length);
        led.setLength(buffer.getLength());
        led.setData(buffer);
        led.start();
        setModeRollingRainbow();
    }

    public PatternType getPatternType() {
        return patternType;
    }

    public void setModeRainbow() {
        patternType = PatternType.RAINBOW;
        ledPattern = LEDPattern.rainbow(255, 255);
    }
    
    public void setModeRollingRainbow() {
        patternType = PatternType.SCROLLING_RAINBOW;
        var rainbow = LEDPattern.rainbow(255, 255);
        ledPattern = rainbow.scrollAtRelativeSpeed(Frequency.ofBaseUnits(0.5, Units.Hertz));;
    }

    public void setModeSolid(Color color) {
        patternType = PatternType.SOLID;
        ledPattern = LEDPattern.solid(getSwappedColor(color));
    }

    public void setModeSolidBlink(Color color) {
        patternType = PatternType.SOLID_BLINK;
        ledPattern =  LEDPattern.solid(getSwappedColor(color)).blink(Seconds.of(0.1));
    }
    public void setModeScanner(Color color, int startIdx, int endIdx, int width) {
        patternType = PatternType.SCANNER;
        this.scanColor = getSwappedColor(color);
        this.scanStart = Math.max(0, startIdx);
        this.scanEnd = Math.min(buffer.getLength() - 1, endIdx);
        this.beamWidth = Math.max(1, width);
        this.scanPos = this.scanStart;
        this.scanDir = 1;
    }

    private Color getSwappedColor(Color color) {
        return new Color(color.red, color.blue, color.green);
    }

    private int ledUpdateCounter = 0;

   @Override
    public void periodic() {
        // 每 3 個迴圈 (約 60ms) 才更新一次 LED，減少 periodic 迴圈負擔
        if (++ledUpdateCounter >= 3) {
            if (patternType == PatternType.SCANNER) {
                updateScanner();
            } else {
                ledPattern.applyTo(buffer);
            }
            led.setData(buffer);
            ledUpdateCounter = 0;
        }
    }
    private void updateScanner() {
        for (int i = 0; i < buffer.getLength(); i++) {
            buffer.setLED(i, Color.kBlack);
        }

        int halfWidth = beamWidth / 2;
        for (int offset = -halfWidth; offset <= halfWidth; offset++) {
            int idx = scanPos + offset;
            if (idx >= scanStart && idx <= scanEnd) {
                double brightness = Math.max(0.2, 1.0 - (Math.abs(offset) * 0.35));
                buffer.setLED(idx, new Color(
                    scanColor.red * brightness,
                    scanColor.green * brightness,
                    scanColor.blue * brightness
                ));
            }
        }

        int minPos = Math.min(scanEnd, scanStart + halfWidth);
        int maxPos = Math.max(scanStart, scanEnd - halfWidth);

        scanPos += scanDir;
        if (scanPos >= scanEnd) {
            scanPos = scanEnd;
            scanDir = -1;
        } else if (scanPos <= scanStart) {
            scanPos = scanStart;
            scanDir = 1;
        }
    }
}
