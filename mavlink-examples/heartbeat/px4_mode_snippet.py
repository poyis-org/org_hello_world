def px4_mode(custom_mode):
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    name = PX4_MAIN.get(main, f"main{main}")
    return name + "." + PX4_AUTO.get(sub, f"sub{sub}") if main == 4 else name
