# Runs a vehicle project with a non-Hertzian wheel-rail contact solver in place
# of the default one. Built with the optional CONTACT-rs solver and not
# installed.

add_executable(orvd_simulate_non_hertzian_contact simulate_non_hertzian_contact.cc)
orvd_configure_first_party_target(orvd_simulate_non_hertzian_contact)
target_link_libraries(orvd_simulate_non_hertzian_contact PRIVATE
    orvd_contact_rs orvd_equilibrium orvd_project_run_records)
