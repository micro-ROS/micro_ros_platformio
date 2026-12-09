Import("projenv")
Import("env")

import glob
import os
import shutil
import subprocess

from SCons.Script import COMMAND_LINE_TARGETS

##########################
#### Global variables ####
##########################

boards_metas = {
    "portenta_h7_m7" : "colcon.meta",
    "nanorp2040connect" : "colcon_verylowmem.meta",
    "teensy41" : "colcon.meta",
    "teensy40" : "colcon.meta",
    "teensy36" : "colcon_lowmem.meta",
    "teensy35" : "colcon_lowmem.meta",
    "teensy32" : "colcon_lowmem.meta",
    "teensy31" : "colcon_lowmem.meta",
    "esp32dev" : "colcon.meta",
    "olimex_e407" :  "colcon.meta",
    "due" : "colcon_verylowmem.meta",
    "zero" : "colcon_verylowmem.meta",
    "pico": "colcon.meta"
}

project_options = env.GetProjectConfig().items(env=env["PIOENV"], as_dict=True)
main_path = os.path.realpath(".")
global_env = DefaultEnvironment()
extra_packages_path = "{}/extra_packages".format(env['PROJECT_DIR'])

# Do not include build folder
env['SRC_FILTER'] += ' -<build/include/*>'

is_native = env.get("PIOPLATFORM") == "native"
skip_build_targets = set(["clean_microros", "clean_libmicroros", "_idedata", "idedata"])


#########################################
#### Native Sim MCU target (Linux)   ####
#########################################

def _has_rmw_uxrce(ws_dir):
    if not ws_dir:
        return False
    return (
        os.path.isfile(os.path.join(ws_dir, "install", "rmw_microxrcedds", "lib", "librmw_microxrcedds.so"))
        or os.path.isfile(os.path.join(ws_dir, "install", "lib", "librmw_microxrcedds.so"))
    )


def _find_or_build_sim_mcu_ws(distro):
    candidates = [
        os.environ.get("SIM_MCU_WS", ""),
        os.path.expanduser("~/.cache/micro_ros_platformio/sim_mcu_ws/{}".format(distro)),
        os.path.join(main_path, "build_sim_mcu", distro),
        "/opt/hosturos_ws",
    ]
    for cand in candidates:
        if _has_rmw_uxrce(cand):
            return os.path.realpath(cand)

    if not skip_build_targets.isdisjoint(set(COMMAND_LINE_TARGETS)):
        return None

    # Auto-build if ROS 2 is available on the host
    ros_setup = "/opt/ros/{}/setup.bash".format(distro)
    if os.path.isfile(ros_setup) or os.environ.get("AMENT_PREFIX_PATH"):
        target_ws = os.path.expanduser("~/.cache/micro_ros_platformio/sim_mcu_ws/{}".format(distro))
        build_script = os.path.join(main_path, "sim_mcu", "build_client_ws.sh")
        print("[sim_mcu] Building native micro-ROS client workspace in {} (distro={}) ...".format(target_ws, distro))
        cmd = ["bash", build_script, target_ws, distro]
        if os.path.isdir(extra_packages_path):
            cmd.append(extra_packages_path)
        subprocess.check_call(cmd)
        if _has_rmw_uxrce(target_ws):
            return os.path.realpath(target_ws)

    print(
        "\n[sim_mcu] ERROR: Native micro-ROS client workspace not found for distro '{}'.\n"
        "  Run:  {}/sim_mcu/build_client_ws.sh <ws_dir> {}\n"
        "  Then: SIM_MCU_WS=<ws_dir> pio run -e {}\n".format(
            distro, main_path, distro, env["PIOENV"]
        )
    )
    env.Exit(1)


def configure_sim_mcu():
    microros_distro = project_options.get(
        "board_microros_distro", os.environ.get("ROS_DISTRO", "jazzy")
    ).strip() or "jazzy"
    raw_transport = project_options.get("board_microros_transport", "sim_udp").strip()
    microros_transport = "custom" if raw_transport == "custom" else "sim_udp"

    ws = _find_or_build_sim_mcu_ws(microros_distro)
    ros_root = "/opt/ros/{}".format(microros_distro)

    inc_dirs = [
        os.path.join(main_path, "platform_code"),
        os.path.join(main_path, "platform_code", "native"),
        os.path.join(main_path, "platform_code", "native", microros_transport),
    ]
    lib_dirs = []
    discovered_libs = []

    if ws:
        install_dir = os.path.join(ws, "install")
        # Support both isolated (install/<pkg>/include/<pkg>) and merged (install/include/<pkg>) layouts
        for pattern in [
            os.path.join(install_dir, "*", "include", "*"),
            os.path.join(install_dir, "*", "include"),
            os.path.join(install_dir, "include", "*"),
            os.path.join(install_dir, "include"),
        ]:
            for d in sorted(glob.glob(pattern)):
                if os.path.isdir(d) and d not in inc_dirs:
                    inc_dirs.append(d)

        for pattern in [
            os.path.join(install_dir, "*", "lib"),
            os.path.join(install_dir, "lib"),
        ]:
            for d in sorted(glob.glob(pattern)):
                if os.path.isdir(d) and d not in lib_dirs:
                    lib_dirs.append(d)

    if os.path.isdir(ros_root):
        for pattern in [
            os.path.join(ros_root, "include", "*"),
            os.path.join(ros_root, "include"),
        ]:
            for d in sorted(glob.glob(pattern)):
                if os.path.isdir(d) and d not in inc_dirs:
                    inc_dirs.append(d)
        ros_lib = os.path.join(ros_root, "lib")
        if os.path.isdir(ros_lib) and ros_lib not in lib_dirs:
            lib_dirs.append(ros_lib)

    # Core micro-ROS & RCL libraries (only add if present in lib_dirs)
    def _has_lib(name):
        fname = "lib{}.so".format(name)
        return any(os.path.isfile(os.path.join(d, fname)) for d in lib_dirs)

    core_libs = [
        "micro_ros_utilities",
        "rclc_lifecycle",
        "rclc_parameter",
        "rclc",
        "rcl_action",
        "rcl",
        "rcutils",
        "microxrcedds_client",
        "microcdr",
        "rosidl_runtime_c",
        "rosidl_typesupport_microxrcedds_c",
        "rosidl_typesupport_c",
        "rmw",
    ]
    for lib in core_libs:
        if _has_lib(lib):
            discovered_libs.append(lib)

    # Auto-discover all rosidl C message/service/action libraries in the Sim MCU workspace
    # (includes std_msgs, geometry_msgs, example_interfaces, rcl_interfaces, and any extra_packages)
    if ws:
        for d in lib_dirs:
            if not d.startswith(ws):
                continue
            for suffix in (
                "*__rosidl_generator_c.so",
                "*__rosidl_typesupport_c.so",
                "*__rosidl_typesupport_microxrcedds_c.so",
            ):
                for so_path in sorted(glob.glob(os.path.join(d, "lib" + suffix))):
                    lib_name = os.path.basename(so_path)[3:-3]
                    if lib_name not in discovered_libs:
                        discovered_libs.append(lib_name)

    # Also include standard ROS 2 interface libs from /opt/ros/<distro>/lib if not already covered
    std_pkgs = [
        "builtin_interfaces",
        "action_msgs",
        "unique_identifier_msgs",
        "service_msgs",
        "rcl_interfaces",
        "std_msgs",
        "std_srvs",
        "geometry_msgs",
        "sensor_msgs",
        "nav_msgs",
        "example_interfaces",
        "control_msgs",
        "tf2_msgs",
        "diagnostic_msgs",
        "trajectory_msgs",
        "lifecycle_msgs",
        "statistics_msgs",
    ]
    for pkg in std_pkgs:
        for suffix in (
            "__rosidl_generator_c",
            "__rosidl_typesupport_c",
            "__rosidl_typesupport_microxrcedds_c",
        ):
            lib_name = pkg + suffix
            if lib_name not in discovered_libs and _has_lib(lib_name):
                discovered_libs.append(lib_name)

    discovered_libs.extend(["pthread", "m"])

    defines = [
        ("SIM_MCU", 1),
        ("MICRO_ROS_TRANSPORT_SIM_MCU", 1),
        ("MICRO_ROS_TRANSPORT_NATIVE_{}".format(microros_transport.upper()), 1),
        ("MICRO_ROS_DISTRO_{}".format(microros_distro.upper()), 1),
    ]

    for target_env in (global_env, env, projenv):
        target_env.Prepend(CPPPATH=inc_dirs)
        target_env.Append(CPPDEFINES=defines)

    rpath_flags = ["-Wl,--disable-new-dtags"] + ["-Wl,-rpath," + d for d in lib_dirs]
    rmw_flags = ["-Wl,--no-as-needed", "-lrmw_microxrcedds", "-Wl,--as-needed"]

    for target_env in (global_env, projenv):
        target_env.Append(LIBPATH=lib_dirs)
        target_env.Append(LINKFLAGS=rpath_flags + rmw_flags)
        target_env.Append(LIBS=discovered_libs)

    # Compile only native Sim MCU sources from this library
    src_filter = "-<*> +<platform_code/native/host_main.cpp>"
    if microros_transport != "custom":
        src_filter += " +<platform_code/native/{}/micro_ros_transport.cpp>".format(microros_transport)
    env['SRC_FILTER'] = src_filter


if is_native:
    configure_sim_mcu()
else:
    board = env['BOARD']
    framework = env['PIOFRAMEWORK'][0]
    selected_board_meta = boards_metas[board] if board in boards_metas else "colcon.meta"

    # Retrieve the required distro
    microros_distro = global_env.BoardConfig().get("microros_distro", "")

    # Retrieve the required transport. Default serial
    microros_transport = global_env.BoardConfig().get("microros_transport", "serial")

    # Retrieve the user meta. Default none
    microros_user_meta = "{}/{}".format(env['PROJECT_DIR'], global_env.BoardConfig().get("microros_user_meta", ""))

    ################################
    #### Library custom targets ####
    ################################

    def shell_safe_flags(flags):
        """Drop flags carrying shell metacharacters before they reach CMake.

        These end up verbatim in CMAKE_C_FLAGS_INIT, which CMake writes into
        build.make, which /bin/sh then parses. ESP32 Arduino core 3.x ships
        -DCHIP_ADDRESS_RESOLVE_IMPL_INCLUDE_HEADER=<lib/.../AddressResolve_DefaultImpl.h>;
        the angle brackets are redirection to the shell, so every single compile
        fails with "Syntax error: ';' unexpected" and the real cause is invisible.
        micro-ROS does not build the code these flags are for, so dropping them
        costs nothing.

        The flag lists are flattened first: espressif32 platform 8.x appends the
        whole framework flag list to CFLAGS/CXXFLAGS as a single nested list.
        """
        return [f for f in map(str, env.Flatten(flags)) if not any(c in f for c in "<>")]


    def sdkconfig_include_flags():
        """Include dirs holding the ESP-IDF sdkconfig.h, as -I flags.

        ESP32 Arduino core 3.x headers (e.g. newlib's sys/reent.h) include
        sdkconfig.h, which lives in a per-flash-mode directory that the framework
        only adds to CPPPATH, not to the compiler flags passed to CMake. Other
        frameworks have no sdkconfig.h, so this is a no-op for them.

        idf_compat/ is put first so its sdkconfig.h wrapper is picked up before
        the framework's own.
        """
        dirs = dict.fromkeys(env.subst(str(d)) for d in env.Flatten(env.get("CPPPATH", [])))
        sdkconfig_dirs = [d for d in dirs if os.path.isfile(os.path.join(d, "sdkconfig.h"))]
        if not sdkconfig_dirs:
            return []
        return ["-I" + d for d in [main_path + "/idf_compat"] + sdkconfig_dirs]


    def clean_microros_callback(*args, **kwargs):
        library_path = main_path + '/libmicroros'
        build_path = main_path + '/build'

        # Delete library and build folders
        shutil.rmtree(library_path, ignore_errors=True)
        shutil.rmtree(build_path, ignore_errors=True)

        print("micro-ROS library cleaned!")
        os._exit(0)

    if "clean_microros" not in global_env.get("__PIO_TARGETS", {}):
        global_env.AddCustomTarget("clean_microros", None, clean_microros_callback, title="Clean Micro-ROS", description="Clean Micro-ROS build environment")

    def clean_libmicroros_callback(*args, **kwargs):
        library_path = main_path + '/libmicroros'

        # Delete libmicroros folder
        shutil.rmtree(library_path, ignore_errors=True)

        print("libmicroros cleaned")
        os._exit(0)

    if "clean_libmicroros" not in global_env.get("__PIO_TARGETS", {}):
        global_env.AddCustomTarget("clean_libmicroros", None, clean_libmicroros_callback, title="Clean libmicroros", description="Clean libmicroros")


    def build_microros(*args, **kwargs):
        ##############################
        #### Install dependencies ####
        ##############################

        pip_packages = [x.split("==")[0] for x in os.popen('{} -m pip freeze'.format(env['PYTHONEXE'])).read().split('\n')]
        required_packages = ["catkin-pkg", "lark-parser", "colcon-common-extensions", "importlib-resources", "pyyaml", "pytz", "markupsafe==2.0.1", "empy==3.3.4"]
        if all([x in pip_packages for x in required_packages]):
            print("All required Python pip packages are installed")

        for p in [x for x in required_packages if x not in pip_packages]:
            print('Installing {} with pip at PlatformIO environment'.format(p))
            env.Execute('$PYTHONEXE -m pip install {}'.format(p))

        import microros_utils.library_builder as library_builder

        #################################
        #### Build micro-ROS library ####
        #################################

        print("Configuring {} with transport {}".format(board, microros_transport))

        common_flags = shell_safe_flags(env['CCFLAGS']) + sdkconfig_include_flags()

        cmake_toolchain = library_builder.CMakeToolchain(
            main_path + "/platformio_toolchain.cmake",
            env['CC'],
            env['CXX'],
            env['AR'],
            "{} {} -Wno-error=implicit-function-declaration -DCLOCK_MONOTONIC=0 -D'__attribute__(x)='".format(
                ' '.join(shell_safe_flags(env['CFLAGS'])), ' '.join(common_flags)),
            "{} {} -fno-rtti -DCLOCK_MONOTONIC=0 -D'__attribute__(x)='".format(
                ' '.join(shell_safe_flags(env['CXXFLAGS'])), ' '.join(common_flags))
        )

        python_env_path = env['PROJECT_CORE_DIR'] + "/penv/bin/activate"
        builder = library_builder.Build(library_folder=main_path, packages_folder=extra_packages_path, distro=microros_distro, python_env=python_env_path)
        builder.env = env.get("ENV", os.environ.copy())
        builder.run('{}/metas/{}'.format(main_path, selected_board_meta), cmake_toolchain.path, microros_user_meta)

        #######################################################
        #### Add micro-ROS library/includes to environment ####
        #######################################################

        # Add library
        if (board == "portenta_h7_m7" or board == "nanorp2040connect" or board == "pico"):
            # Workaround for including the library in the linker group
            #   This solves a problem with duplicated symbols in Galactic
            global_env["_LIBFLAGS"] = "-Wl,--start-group " + global_env["_LIBFLAGS"] + " -l{} -Wl,--end-group".format(builder.library_name)
        else:
            global_env.Append(LIBS=[builder.library_name])

        # Add library path
        global_env.Append(LIBPATH=[builder.library_path])

    def update_env():
        # Add required defines
        global_env.Append(CPPDEFINES=[("CLOCK_MONOTONIC", 1)])

        # Add micro-ROS include path
        global_env.Append(CPPPATH=[main_path + "/libmicroros/include"])

        # Add micro-ROS include path to library include path
        env.Append(CPPPATH=[main_path + "/libmicroros/include"])

        # Add platformio library general include path
        global_env.Append(CPPPATH=[
            main_path + "/platform_code",
            main_path + "/platform_code/{}/{}".format(framework, microros_transport)])

        # Add platformio library general to library include path
        env.Append(CPPPATH=[
            main_path + "/platform_code",
            main_path + "/platform_code/{}/{}".format(framework, microros_transport)])

        if (board == "teensy31" or board == "teensy35" or board == "teensy36"):
            projenv.Append(LINKFLAGS=["--specs=nosys.specs"])

        # Add micro-ROS defines to user application
        projenv.Append(CPPDEFINES=[('MICRO_ROS_TRANSPORT_{}_{}'.format(framework.upper(), microros_transport.upper()), 1)])
        projenv.Append(CPPDEFINES=[('MICRO_ROS_DISTRO_{} '.format(microros_distro.upper()), 1)])

        # Include path for framework
        global_env.Append(CPPPATH=[main_path + "/platform_code/{}".format(framework)])

        # Add clock implementation
        env['SRC_FILTER'] += ' +<platform_code/{}/clock_gettime.cpp>'.format(framework)

        # Add transport sources according to the framework and the transport
        env['SRC_FILTER'] += ' +<platform_code/{}/{}/micro_ros_transport.cpp>'.format(framework, microros_transport)


    # Do not build library on clean_microros target or when IDE fetches C/C++ project metadata
    if skip_build_targets.isdisjoint(set(COMMAND_LINE_TARGETS)):
        build_microros()

    update_env()
