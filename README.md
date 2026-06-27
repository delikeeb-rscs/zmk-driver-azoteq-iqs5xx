# ZMK driver for Azoteq IQS5XX trackpads

## Compatibility

This driver should work with any IQS5XX based trackpad. However, it has only been tested and known to work with the following models:

- TPS43 (Reached EOL)
- TPS65 (Reached EOL) per @Mac10goesBRRRT

Feel free to send a pull request if you test with any of the following models:

- TPR40
- TPR48
- TPR54
- TPE60
- TPE48
- TPS48

## Supported features

- Trackpad movement.
- Single finger tap: Reported as a left click.
- Two finger tap: Reported as a right click.
- Tap-to-drag with delayed single-click decisions and buffered motion.
- Legacy press and hold, with optional lift-and-resume drag.
- Vertical scroll.
- Horizontal scroll.

## Usage

- Specify a node with the "azoteq,iqs5xx" compatible inside an i2c node in your keyboard overlay.
- Reference it from an input listener:

```
/ {
    tps43_input: tps43_input {
        compatible = "zmk,input-listener";
        device = <&tps43>;
    };
};

&arduino_i2c {
    status = "okay";
    tps43: iqs5xx@74 {
        status = "okay";
        compatible = "azoteq,iqs5xx";
        reg = <0x74>;

        reset-gpios = <&arduino_header 14 GPIO_ACTIVE_LOW>;
        rdy-gpios = <&arduino_header 15 GPIO_ACTIVE_HIGH>;

        /*
         * Potentially non-exhaustive list of configuration options.
         * See: dts/bindings/input/azoteq,iqs5xx-common.yaml for a full list.
         */
        one-finger-tap;
        tap-to-drag;
        tap-time-ms = <50>;
        tap-movement-threshold = <8>;
        tap-drag-window-ms = <220>;
        tap-drag-distance = <80>;
        tap-drag-stationary-ms = <40>;
        drag-release-delay-ms = <200>;
        two-finger-tap;

        scroll;
        natural-scroll-y;
        natural-scroll-x;
        scroll-divisor = <32>;
        scroll-axis-lock-threshold = <6>;
        scroll-accel-threshold = <18>;
        scroll-accel-percent = <140>;

        bottom-beta = <3>;
        stationary-threshold = <2>;
        motion-filter-alpha = <96>;
        motion-filter-alpha-fast = <224>;
        motion-filter-threshold = <10>;
        pointer-scale-percent-slow = <80>;
        pointer-scale-percent-fast = <90>;
        pointer-scale-threshold = <12>;

        switch-xy;
    };
};
```

