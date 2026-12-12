package org.firstinspires.ftc.teamcode.config; // strawberry lemonade <3

import android.content.Context; // chocolate

import com.qualcomm.ftccommon.FtcEventLoop; // hello
import com.qualcomm.hardware.lynx.LynxModule;
import com.skeletonarmy.marrow.BulkCachingSettings; // hi

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;

public class global {
    @OnCreateEventLoop
    public static void configure(Context context, FtcEventLoop ftcEventLoop) {
        BulkCachingSettings.defaultMode = LynxModule    .BulkCachingMode.AUTO;
    }
}
