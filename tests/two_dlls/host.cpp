// The flight module in one DLL and a user of its Control in another one, unloaded and loaded again
// in every order that is allowed: the user lets go of its Control before the module is unloaded.
#include <cstdio>
#include <string>

#include <flecs.h>

#include "api.hpp"

#if defined(_WIN32)
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace
{
#if defined(_WIN32)
    using Library = HMODULE;
    Library open_library(const char* path)
    {
        return LoadLibraryA(path);
    }
    void* symbol(Library library, const char* name)
    {
        return reinterpret_cast<void*>(GetProcAddress(library, name));
    }
    void close_library(Library library)
    {
        FreeLibrary(library);
    }
#else
    using Library = void*;
    Library open_library(const char* path)
    {
        return dlopen(path, RTLD_NOW | RTLD_LOCAL);
    }
    void* symbol(Library library, const char* name)
    {
        return dlsym(library, name);
    }
    void close_library(Library library)
    {
        dlclose(library);
    }
#endif

    template <typename Function>
    Function get(Library library, const char* name)
    {
        return reinterpret_cast<Function>(symbol(library, name));
    }
} // namespace

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::printf("usage: two_dlls <runtime> <editor>\n");
        return 2;
    }
    flecs::world world;
    int failed = 0;
    Library editor = nullptr;
    for (int round = 0; round < 6; ++round)
    {
        const Library runtime = open_library(argv[1]);
        editor = editor ? editor : open_library(argv[2]);
        if (!runtime || !editor)
        {
            std::printf("cannot open the libraries\n");
            return 2;
        }
        const fm::ecs::Control* control = get<runtime_open_fn>(runtime, "runtime_open")(world.c_ptr());
        if (!control)
        {
            std::printf("the module does not load\n");
            return 2;
        }
        get<editor_open_fn>(editor, "editor_open")(control);
        const std::uint64_t aircraft = world.lookup("Viper 1").id();
        const std::uint64_t other = world.lookup("Viper 2").id();
        const auto send = get<editor_send_fn>(editor, "editor_send");
        send(aircraft, other);
        world.progress(0.02f);
        world.progress(0.02f);
        failed += get<editor_check_fn>(editor, "editor_check")(aircraft);

        send(aircraft, other); // on their way while it is unloaded
        get<editor_close_fn>(editor, "editor_close")();
        if (round % 2 == 0)
        {
            close_library(editor);
            editor = nullptr;
        }
        if (round % 3 != 0)
        {
            world.progress(0.02f);
        }
        get<runtime_close_fn>(runtime, "runtime_close")(world.c_ptr());
        close_library(runtime);
        world.progress(0.02f);
        std::printf("round %d: %d failed\n", round, failed);
    }
    if (editor)
    {
        close_library(editor);
    }
    return failed;
}
