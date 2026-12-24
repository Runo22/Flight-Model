// tests/test_main.cpp with a QApplication that needs no screen.
#include <QApplication>

int run_tests(int argc, char** argv);

int main(int argc, char** argv)
{
    if (!qEnvironmentVariableIsSet("QT_QPA_PLATFORM"))
    {
        qputenv("QT_QPA_PLATFORM", "offscreen");
    }
    QApplication app(argc, argv);
    return run_tests(argc, argv);
}
