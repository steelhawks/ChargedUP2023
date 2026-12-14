package frc.lib.util;

import java.util.function.BooleanSupplier;

import org.wpilib.command2.button.Trigger;

public class GamepadAxisButton extends Trigger {
	
	public GamepadAxisButton(BooleanSupplier bs) {
		super(bs);
	}
}
