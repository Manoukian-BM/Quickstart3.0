package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Motor PID 2250 RPM V2", group = "RPM")
public class motorpid extends LinearOpMode {

    private static final double TICKS_POR_VOLTA = 28.0;
    private static final double RPM_ALVO = 2250.0;

    // Potencia base de 90%. O PID ajusta a potencia total.
    private static final double FEEDFORWARD = 0.90;

    private static final double KP = 0.0005;
    private static final double KI = 0.0002;
    private static final double KD = 0.0;

    private static final double INTEGRAL_MAX = 1.0 / KI;
    private static final double TOLERANCIA_RPM = 10.0;
    private static final double FILTRO = 0.3;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, "motor");
        DcMotor motorPorta3 = hardwareMap.get(DcMotor.class, "motorPorta3");
        motorPorta3.setPower(0.0);
        motorPorta3.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        VoltageSensor sensorTensao = null;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            if (sensor.getVoltage() > 0) {
                sensorTensao = sensor;
                break;
            }
        }

        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("START: acelera para 2400 RPM.");
        telemetry.addLine("STOP: desliga o motor.");
        telemetry.addData("Feedforward", "90%%");
        telemetry.addData("Ticks por volta", TICKS_POR_VOLTA);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        ElapsedTime timer = new ElapsedTime();

        double tempoAnterior = timer.seconds();
        double rpmFiltrado =
                motor.getVelocity() * 60.0 / TICKS_POR_VOLTA;
        double rpmAnterior = rpmFiltrado;
        double integral = 0.0;
        double saturadoDesde = -1.0;
        double bateria = sensorTensao != null
                ? sensorTensao.getVoltage() : 12.0;
        double ultimaLeituraBateria = 0.0;

        try {
            if (opModeIsActive()) {
                motorPorta3.setPower(-1.0);
            }
            while (opModeIsActive()) {
                double agora = timer.seconds();
                double dt = agora - tempoAnterior;
                tempoAnterior = agora;

                if (sensorTensao != null
                        && agora - ultimaLeituraBateria >= 0.25) {
                    double tensao = sensorTensao.getVoltage();
                    if (tensao > 0) bateria = tensao;
                    ultimaLeituraBateria = agora;
                }

                double rpmBruto =
                        motor.getVelocity() * 60.0 / TICKS_POR_VOLTA;

                rpmFiltrado += FILTRO * (rpmBruto - rpmFiltrado);

                double rpm = rpmFiltrado;
                double erro = RPM_ALVO - rpm;
                double derivada = 0.0;

                if (dt >= 0.001 && dt <= 0.2) {
                    derivada = -(rpm - rpmAnterior) / dt;

                    double candidata = Range.clip(
                            integral + erro * dt,
                            -INTEGRAL_MAX,
                            INTEGRAL_MAX
                    );

                    double prevista = FEEDFORWARD
                            + KP * erro
                            + KI * candidata
                            + KD * derivada;

                    // Evita acumular integral contra o limite de potencia.
                    boolean saturandoAcima =
                            prevista >= 1.0 && erro > 0;
                    boolean saturandoAbaixo =
                            prevista <= 0.0 && erro < 0;

                    if (!saturandoAcima && !saturandoAbaixo) {
                        integral = candidata;
                    }
                }

                rpmAnterior = rpm;

                double potencia = Range.clip(
                        FEEDFORWARD
                                + KP * erro
                                + KI * integral
                                + KD * derivada,
                        0.0,
                        1.0
                );

                motor.setPower(potencia);

                if (potencia >= 0.999 && erro > TOLERANCIA_RPM) {
                    if (saturadoDesde < 0) saturadoDesde = agora;
                } else {
                    saturadoDesde = -1.0;
                }

                telemetry.addData("RPM alvo", "%.0f", RPM_ALVO);
                telemetry.addData(
                        "RPM atual", "%.0f (bruto %.0f)", rpm, rpmBruto);
                telemetry.addData("Erro RPM", "%.0f", erro);
                telemetry.addData("FF", "%.0f%%", FEEDFORWARD * 100);
                telemetry.addData("Potencia", "%.1f%%", potencia * 100);
                telemetry.addData(
                        "Correcao PI", "P %.1f%% / I %.1f%%",
                        KP * erro * 100, KI * integral * 100);
                telemetry.addData("Bateria", "%.2f V", bateria);

                if (saturadoDesde >= 0
                        && agora - saturadoDesde >= 3.0) {
                    telemetry.addLine(
                            "100% e abaixo da meta: confira carga, bateria e encoder.");
                } else if (Math.abs(erro) <= TOLERANCIA_RPM) {
                    telemetry.addLine("Na meta: 2400 +/- 10 RPM.");
                } else {
                    telemetry.addLine("Ajustando velocidade...");
                }

                telemetry.update();
                sleep(20);
            }
        } finally {
            try {
                motor.setPower(0);
            } finally {
                motorPorta3.setPower(0.0);
            }
        }
    }
}