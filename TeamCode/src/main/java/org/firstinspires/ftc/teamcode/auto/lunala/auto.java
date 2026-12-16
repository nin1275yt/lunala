package org.firstinspires.ftc.teamcode.auto.lunala;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.skeletonarmy.marrow.prompts.OptionPrompt;

import org.firstinspires.ftc.teamcode.enums.enums;

public class auto extends OpMode {
    @Override
    public void init() {
        prompter.prompt("alliance", new OptionPrompt<>("Select Alliance", enums.ALLIANCE.RED, enums.ALLIANCE.BLUE))
                .prompt("start_pos", new OptionPrompt<>("Starting Position", enums.STARTING_POS.TOP, enums.STARTING_POS.BOTTOM))
                .onComplete(this::onPromptsComplete);
    }
    @Override
    public void init_loop() {

    }
    @Override
    public void start() {

    }

    @Override
    public void loop() {

    }
    @Override
    public void stop() {

    }
}
