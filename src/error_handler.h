#ifndef ERROR_HANDLER_H
#define ERROR_HANDLER_H

#include <string>
#include <vector>
#include <fstream>
#include <iostream>

/**
 * Global error handler for the Drone Mapper simulation.
 * Collects recoverable errors and logs them to input_errors.txt.
 * Handles unrecoverable errors with screen output.
 * NEVER uses exit() - allows program to finish naturally.
 */
class ErrorHandler {
public:
    static ErrorHandler& instance() {
        static ErrorHandler handler;
        return handler;
    }

    // Log a recoverable error (will be written to input_errors.txt)
    void add_recoverable_error(const std::string& error_message) {
        recoverable_errors.push_back(error_message);
    }

    // Report an unrecoverable error and mark simulation as failed
    void set_unrecoverable_error(const std::string& error_message) {
        unrecoverable_error = error_message;
        has_unrecoverable_error = true;
    }

    // Write all recoverable errors to file (only if there are any)
    void write_errors_to_file(const std::string& filepath) {
        if (recoverable_errors.empty()) {
            return;  // Don't create file if no errors
        }

        std::ofstream file(filepath);
        if (!file.is_open()) {
            std::cerr << "Warning: Could not open " << filepath << " for writing errors.\n";
            return;
        }

        for (const auto& error : recoverable_errors) {
            file << error << "\n";
        }
        file.close();
    }

    // Check if unrecoverable error occurred
    bool has_error() const {
        return has_unrecoverable_error;
    }

    // Get unrecoverable error message
    std::string get_error_message() const {
        return unrecoverable_error;
    }

    // Print unrecoverable error to screen before program terminates
    void print_final_error() const {
        if (has_unrecoverable_error) {
            std::cerr << "\nFATAL ERROR: " << unrecoverable_error << "\n";
        }
    }

    // Get count of recoverable errors
    int error_count() const {
        return recoverable_errors.size();
    }

private:
    ErrorHandler() : has_unrecoverable_error(false) {}

    std::vector<std::string> recoverable_errors;
    std::string unrecoverable_error;
    bool has_unrecoverable_error;
};

#endif // ERROR_HANDLER_H
