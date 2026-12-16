package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.lunala.Constants;
import org.firstinspires.ftc.teamcode.enums.enums;

public class LEDSS {
    private final Servo led;
    private final DigitalChannel red, green;
    private final boolean servo;
    private enums.DEBUG_LED lastColor;
    public LEDSS(Servo led) {
        this.led = led;
        this.red = null;
        this.green = null;
        this.servo = true;
        this.init();
    }
    public LEDSS(DigitalChannel red, DigitalChannel green) {
        this.led = null;
        this.red = red;
        this.green = green;
        this.servo = false;
        this.init();
    }
    private void init() {
        if (servo) led.setPosition(Constants.LED.INIT);
        else {
            red.setMode(DigitalChannel.Mode.OUTPUT);
            green.setMode(DigitalChannel.Mode.OUTPUT);
            red.setState(false);
            green.setState(false);
            lastColor = enums.DEBUG_LED.AMBER;
        }
    }
    public void setColor(double color) {
        led.setPosition(color);
    }
    public void setColor(enums.DEBUG_LED color) {
        if (lastColor == color) return;
        if (color == enums.DEBUG_LED.AMBER) {
            red.setState(false);
            green.setState(false);
        }
        if (color == enums.DEBUG_LED.RED) {
            red.setState(true);
            green.setState(false);
        }
        if (color == enums.DEBUG_LED.GREEN) {
            red.setState(false);
            green.setState(true);
        }
        if (color == enums.DEBUG_LED.OFF) {
            red.setState(true);
            green.setState(true);
        }
        lastColor = color;
    }
}
