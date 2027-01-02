// orvd_vehicle_modeling_service: the resident command layer a graphical
// modelling tool drives over one vehicle project.
//
// The service is deliberately thin. It parses a request, calls
// orvd::vehicle_project and orvd::vehicle_project_editing, and writes the
// answer: the protocol's JSON lives here, and every rule an edit, a check or a
// project file follows lives there. It opens a vehicle from its own files, a
// project from its project file, or a new project from a template. It saves
// <name>.orvd_project.json and publishes its imported datasets beside it in
// the directory a request names. Bundled templates are read-only project files
// in project_templates beside the starting point catalogue.
//
// PROTOCOL
//
// Newline-delimited JSON over standard input and standard output. Each request
// is one line holding one JSON object. Every request line, well formed or not,
// receives exactly one response line, in request order, written and flushed
// before the next line is read. Nothing else is written to standard output;
// text for people goes to standard error. --data-root DIRECTORY supplies the public
// data library. --examples-root DIRECTORY supplies wheel profiles for editable examples.
// The end of input ends the service with exit code 0.
//
// Both ends are our own processes, so a request is read leniently: fields may
// come in any order, fields a command does not use are ignored, and a field
// given twice takes its last value. Only what a command uses is checked, and
// every argument a command shows below is one it uses: a request missing one
// is refused and changes nothing. An absent argument is never read as null or
// as empty.
//
// Request
//   {"id": <integer>, "command": "<command>", <arguments>...}
//   The id is echoed exactly as given and is otherwise unused.
//
// Response to an accepted command
//   {"id": <id>, "ok": true, "revision": <integer>, "can_undo": <bool>,
//    "can_redo": <bool>, "has_unsaved_changes": <bool>, "result": {...}}
//   revision, can_undo, can_redo and has_unsaved_changes describe the session
//   after the command. All four are null while nothing is open, when only
//   get_session, list_vehicle_projects and list_definitions are answered. Opening a vehicle or a
//   project, or a new project from a template, starts at revision 0; every
//   accepted edit, undo and redo adds one. A save that changes the stored manifest path or
//   the vehicle's names also adds one. Undo restores an earlier project and advances the revision.
//   has_unsaved_changes says whether the project differs
//   from the state last saved or, before any save, from the state it was
//   opened with. It follows undo and redo: undoing back to that state leaves
//   nothing unsaved, and an edit made after undoing past it leaves the changes
//   unsaved until the next save.
//
// Response to a refused command
//   {"id": <id>, "ok": false,
//    "error": {"subject": <subject> or null, "property": "<name>" or null,
//              "message": "<text>", "message_zh": "<text>" or null}}
//   A refused command changes nothing. subject and property name what the
//   refusal concerns when it concerns them; for add_element, subject is the
//   element that was to be created. id is null when the line holds no JSON
//   object with an id. message is in English. message_zh is the same in Chinese,
//   null for a message that reasons_in_chinese.cc does not have.
//
// Values
//   element        {"kind": "<element kind>", "name": "<slash-separated object address>"}
//                  The world origin also carries "builtin": true and its bilingual title.
//   element kind   one of, in this order: rigid_body, fixed_frame,
//                  angle_driven_frame, revolute_joint, ball_rpy_joint,
//                  prismatic_joint, weld_joint,
//                  translational_spring_damper, roll_spring_damper_couple,
//                  series_spring_viscous_damper,
//                  point_to_point_series_spring_bilinear_damper,
//                  saturated_piecewise_linear_damper,
//                  reference_frame_linear_bushing,
//                  point_to_point_linear_spring_damper,
//                  point_to_point_hysteretic_spring, frame_pair_constraint,
//                  distance_constraint, coordinate_coupling_constraint,
//                  contact_carrier, contact_interface, tyre_road_contact,
//                  active_torque_couple, visual_box, visual_cylinder,
//                  visual_sphere, visual_axes
//   settings word  one of gravity, vehicle_identity, initial_conditions, simulation_settings,
//                  wheel, contact_computation, track_geometry, track_cross_section,
//                  track_irregularity, spectrum_parameters, alignment, longitudinal_level,
//                  gauge_narrowing, track_roll: the project's settings, never created, removed,
//                  renamed or named by a reference
//   subject        {"element": <element>}, {"instance": "<instance address>"},
//                  {"settings": "<settings word>"} or
//                  {"sequence": {"group": "<word>", "table": "<word>", "index": <row> or null}}.
//                  A null index selects the table; row indices are zero based.
//   title          {"en": "<text>", "zh": "<text>"}: a text for people, in
//                  English and in Chinese
//   vector         [x, y, z]
//   rotation       [[r00, r01, r02], [r10, r11, r12], [r20, r21, r22]], the
//                  rows of a rotation matrix; rotation_a_from_b takes b
//                  components to a components
//
// Name spaces
//   Rigid bodies, fixed frames and angle-driven frames share one name space,
//   in which "world" is taken as well; the four joint kinds share one with the
//   constraints; the eight force element kinds share one; the four visual part
//   kinds share one;
//   contact carriers, contact interfaces, tyre-road contacts and active torque
//   couples have one each.
//   No two elements of one name space have the same name, while elements of
//   different name spaces may: a wheelset body and its contact carrier, for
//   instance.
//
// Properties
//   A subject's properties are named by its record members'
//   own names, which state meaning and unit. An element kind's list holds its
//   record's members. A rigid body's leaves out whether it moves freely in the
//   world, which its attachment states. A tyre-road contact's also holds its
//   tyre parameters' members. Initial values appear alongside the bodies, joints,
//   force elements, contact carriers and tyre-road contacts that own them. Settings list their
//   record's members, a member of a record held inside under the holding
//   member's name, a dot and its own (friction.static_coefficient):
//     gravity              the gravitational acceleration the project is
//                          checked under
//     vehicle_identity     the vehicle name and the mechanical definition
//                          identifier
//     initial_conditions   the reference frame (read-only) and the load condition
//     simulation_settings  duration, output interval, internal step budget and active method parameters;
//                          integer counts and seconds use decimal text on the editing protocol
//     wheel, contact_computation  wheel and computational settings in the contact record
//     track_geometry       line parameters
//     track_cross_section  rail profile, gauge, measuring depth and rail cant
//     track_irregularity   the irregularity source (read-only)
//     spectrum_parameters  station grid, placement and realization seed of a generated field
//     alignment, longitudinal_level, gauge_narrowing, track_roll  one irregularity channel each
//   A property is described as
//     {"name": "<name>", "title": <title>, "value_kind": "<value kind>", "editable": <bool>,
//      "section": <title> or null,
//      "referenced_kinds": [<element kind>, ...], "optional": <bool>, "candidates": [<element>, ...],
//      "choices": ["<token>", ...], "choice_titles": {"<token>": <title>, ...},
//      "row_fields": ["<field name>", ...], "row_field_titles": {"<field name>": <title>, ...}}
//   References and reference_number_rows supply referenced_kinds and candidates
//   relative to the declaring model. Only element_reference supplies optional.
//   Tokens supply choices. With color_swatches: true these list the palette and
//   follow_style, and the value can also be any #RRGGBB colour. Damper curves and
//   reference_number_rows supply row_fields and row_field_titles. Each property's value
//   follows its value kind:
//     number             a JSON number; a count held as an integer is one
//     time_value         a number or {interpolation, points: [{time_seconds, value}, ...]}.
//                        Choices name interpolations; constant_title, time_title and optional
//                        derivative_title label the other quantities. Only set_property accepts
//                        {constant_value: number} to explicitly replace a table with a constant.
//     vector3            a vector
//     rotation           an orientation:
//                        {"matrix_rows": <rotation> or null,
//                         "roll_pitch_yaw_radians": [roll, pitch, yaw] or null}
//                        as read, and {"roll_pitch_yaw_radians": [roll, pitch,
//                        yaw]} and nothing else as set_property and
//                        add_element take it
//     text               a string shown as it is: never an element's own name
//                        and never a reference
//     element_name       a string: the element's own name; setting it renames
//                        the element
//     element_reference  a string naming an element of one of
//                        referenced_kinds, which all lie in one name space, or
//                        null where optional is true and it names none
//     token              a string naming a choice or a custom colour as above
//     reference_number_rows
//                        array of rows, each with a required reference and a number
//                        in row_fields order. One edit replaces all rows together.
//     saturated_piecewise_linear_damper_curve
//                        [{"<row field>": <number>, ...}, ...], each row
//                        giving every one of row_fields; possibly empty
//   A value is also null where the subject holds no value for the property:
//   for example, gravity when the project states none.
//   An orientation is stated by three angles in radians: roll about x, pitch
//   about y and yaw about z, the axes being those of the frame it is stated in
//   (a marker's body's for rotation_in_body_frame), fixed, applied in that
//   order, R = Rz(yaw) Ry(pitch) Rx(roll): the kernel's convention and unit
//   for its Ball-RPY joint. Reading gives the matrix the record holds, or the
//   matrix of a free body's initial quaternion, and three angles that give it, roll
//   and yaw in (-pi, pi] and pitch in [-pi/2, pi/2]; where pitch is pi/2 or
//   -pi/2, yaw is 0 and roll carries the rest. A record holding what is no
//   rotation, by the rule the check applies to it, is read as it is and never
//   repaired: a matrix that is not orthonormal and right-handed within 1e-12
//   has null angles, and an initial quaternion whose norm is not one within
//   1e-12 has null rows and angles. An edit gives the three angles, all
//   finite, and the record then holds the rotation they give, a matrix or a
//   unit quaternion: that is also how such a record is repaired. Reading never
//   rewrites a record.
//   section is where the property is shown: consecutive properties of one
//   section form it. A free body's pose and initial velocity use its reference
//   frame; its initial angular velocity uses the body frame. Every vector3
//   carries component_titles, empty for unnamed components.
//   A stated load condition uses configuration identifier syntax. Visual axes are read-only.
//   Of the settings, line parameters, load condition, gravity,
//   wheel's nominal_rolling_radius_meters and
//   wheel_lateral_datum_magnitude_meters, and the cross section's track_gauge_meters,
//   gauge_measuring_depth_meters and rail_cant_radians (sets the cant for positioning and contact),
//   the contact computation's profile_origin_mode, the simulation settings but for the output
//   interval, and the spectrum parameters are editable, the gravity also while the project states none; the rest is read-only. A numeric settings value is judged no further than
//   being finite: check judges gravity, line geometry and the laid rail profile.
//
// Commands
//
//   get_session
//     result: {"open": false}, or {"open": true, "vehicle_project_file":
//             {"directory": "<path>", "name": "<name>"} or null}
//     Never refused, changes nothing. vehicle_project_file is the project file
//     the session was opened from or last saved as; null for a vehicle opened
//     from its own files or a project started from a template, not saved yet.
//
//   list_vehicle_projects  {"directory": "<path>"}
//     result: {"vehicle_projects": ["<name>", ...]}
//     The names of the projects saved in the directory, sorted: one for each
//     file <name>.orvd_project.json there whose <name> is a project name.
//     Answered whether or not anything is open; changes nothing. Refused when
//     the directory cannot be read.
//
//   open_vehicle  {"vehicle_definition_path": "<path>", "simulation_settings_path": "<path>",
//                  "startup_state_path": "<path>",
//                  "contact_record_path": "<path>", "track_geometry_path": "<path>",
//                  "track_cross_section_path": "<path>",
//                  "visual_definition_path": "<path>" or null}
//     Loads the vehicle, contact, start-up, geometry and cross section. The start-up supplies the
//     initial state and gravity and must match the vehicle, wheel, contact strategy and the rail
//     of the cross section. The check reports contact declaration problems. When given,
//     the visual definition supplies named parts in their owning bodies' frames
//     and the optional wheel section. Opens a new
//     session: revision 0, empty history, no preview, no project file and
//     nothing unsaved. A refused open keeps the session that was open.
//     result: {}
//
//   open_vehicle_project  {"directory": "<path>", "name": "<name>"} or {"file": "<path>"}
//     Opens the named project or the file at the supplied path. A file opened by
//     path or a model-only manifest returns source_file and model_only here and
//     in get_session. A named runnable project returns {} here. Reading refuses
//     only what is wrong with the document; whatever is wrong with the vehicle
//     is reported by check once it is open. Opens a new session as
//     open_vehicle does, associated with that file. A refused open keeps the
//     session that was open.
//
//   new_project_from_template  {"directory": "<path>", "name": "<name>"}
//     result: {}
//     Reads the template <name>.orvd_project.json in that directory, a
//     project file, exactly as open_vehicle_project reads one, and opens a new
//     session over its project as open_vehicle does: revision 0, empty
//     history, no preview, no project file and nothing unsaved, so that
//     save_vehicle_project is refused until save_vehicle_project_as names the
//     project. The template is never written. A refused command keeps the
//     session that was open.
//
//   new_project_from_example  {file, run_template_path, simulation_settings_path}
//     Starts an unnamed project with the example model and the template's run settings.
//
//   Every other command is refused while nothing is open.
//
//   get_model_tree
//     result: {"nodes": [<node>, ...]}
//     node: {"key": "<text>", "title": <title> or null,
//            "subject": <subject> or null, "provided": <bool>,
//            "note": <title> or null,
//            "creates": [{"kind": <element kind>,
//                         "fixed_properties": {"<property name>": <value>,
//                                              ...}}, ...],
//            "attaches": [<element>, ...],
//            "actions": [<panel action>, ...],
//            "can_add_instance": true (on a subsystem list),
//            "owner": "<instance path>" (on nested rows offering creation),
//            "children": [<node>, ...]}
//     Selecting a settings row or a tyre-road contact offers its actions. Each has a command and
//     bilingual title.
//     A choice action has a parameter and options [{label, value}, ...]. A form action has a
//     note, a title or null, that says what it changes, fields, possibly none, with name,
//     bilingual title, kind (text, number, file, files), required flag and accepted filename
//     extensions, and keeps, a list of texts, possibly empty, naming what it leaves unchanged.
//     Initial conditions offer solve_preload to a project without tyres, and
//     solve_running_start to one with tyres or wheel-rail interfaces, in the root or an
//     instance.
//     The project as a model tree is made from its records whatever
//     check would say of them: every element of the outline is one node, exactly once. The nodes
//     are the domains, in this order:
//       Globals         gravity, model identity, initial conditions and simulation settings;
//                       views are not provided
//       Bodies          every rigid body with its markers and visual parts;
//                       items naming a missing body are under "Owner not found"
//       World markers   the world origin and the fixed frames on the world
//       Angle-driven frames  one list, in outline order
//       Joints          one list of the joints, in outline order
//       Force elements  one list of the force elements, in outline order, then
//                       the active torque couples
//       Constraints     one list of the constraints, in outline order
//       Tyre-road       the tyre-road contacts, each offering replace_tyre_parameters
//       Wheel-rail      the wheel and contact computation settings and
//                       the contact carriers, each with the contact interfaces
//                       naming it; interfaces naming a carrier the project does
//                       not have are under "Owner not found". Without a contact
//                       record it has no children and a note saying so.
//       Track           line geometry with its profile tables, cross section and irregularity
//                       with its spectrum parameters and channels, or unconfigured
//       Subsystems      instance rows in declaration order, each with its local domains and instances
//     A model-only project has no Globals or Track, and Wheel-rail only with a
//     contact declaration.
//     Keys are unique in the tree. Element keys follow the element name, descendants
//     follow their parent, and sequence row keys follow declaration indices.
//     Element and instance rows have no title and show their local name; a list of several kinds shows
//     the element kind's title as a tag. subject is what selecting the node selects,
//     null for grouping and informational rows. provided is false for what is not provided
//     yet: such a node has no subject, no offers and no children, and its note
//     says what will be there. note is one line shown with the node:
//     a rigid body's node carries its attachment's note while the body is
//     unattached or conflicting. creates lists what the node's "+" creates,
//     each with the properties a creation is given and cannot change: a marker
//     on its body, a contact interface on its carrier. attaches lists, in
//     outline order, the rigid bodies the node's "+" attaches by a joint
//     (set_attachment): the joints node lists the free bodies that can take a
//     joint and the unattached ones, and creates nothing; every other node's
//     attaches is empty. A node with neither has no "+".
//
//   describe_element_kinds  {"owner": "<instance path>"} (omit owner for the root)
//     result: {"element_kinds": [{"kind": <element kind>, "title": <title>,
//                                 "attachment": <attachment description>
//                                               or null,
//                                 "properties": [<description>, ...]}, ...]}
//     attachment description:
//       {"title": <title>, "free_title": <title>, "joint_title": <title>,
//        "held_at_title": <title>, "joint_kinds": [<element kind>, ...],
//        "body_end_property": "<name>", "other_end_property": "<name>",
//        "free_only_properties": ["<name>", ...], "frames_it_can_be_held_at": [<element>, ...]}
//     Every element kind, in the order above, with the name people know it by
//     and its properties in get_properties order, using the owner's reference frame.
//     An optional link {"title": <title>, "subject": <subject>} leads from
//     this element's properties to related settings.
//     editable says whether the kind's property can be edited at all.
//     attachment is null but for the rigid body, which states how it is
//     attached: free in the world, titled free_title, or by a joint of one of
//     joint_kinds, whose body_end_property (child_frame_name) names the body or
//     one of its fixed frames and whose other_end_property (parent_frame_name)
//     the frame it is held at. The joint a body hangs on is shown under
//     joint_title and the frame it is held at under held_at_title.
//     free_only_properties are the rigid body's properties only a free body
//     has: its initial pose, linear velocity and angular velocity.
//
//   get_outline
//     result: {"vehicle_name": "<name>", "elements": [<element>, ...],
//              "element_groups": [<group>, ...],
//              "contact_record_present": <bool>}
//     group: {"name": "<name>", "members": [<element>, ...],
//             "subgroups": [<group>, ...]}
//     elements lists every element, kind by kind in the order above, each kind
//     in declaration order: the outline order.
//
//   list_definitions {"directory": "<project directory>"} lists projects as {name,file}
//     in that directory. add_instance takes name, optional owner and definition,
//     using a {file} or {data_file} source. It imports the model and returns the new
//     subject, with a bilingual note when the instance supplied the root's shared settings.
//   get_properties  {"subject": <subject>}
//     result: {"properties": [<description> with "value": <value>, ...],
//              "attachment": <attachment> or null, "can_remove": <bool>}
//     An instance can be removed by passing its subject to get_removal_consequences and remove_element.
//     attachment: {"summary": <title>, "note": <title> or null,
//                  "joint": <element> or null, "held_at": <element> or null,
//                  "can_become_free": <bool>, "can_take_joint": <bool>,
//                  "frames_on_body": [<element>, ...],
//                  "frames_it_can_be_held_at": [<element>, ...]}
//     editable says whether this subject's property can be edited. A
//     rotation whose record holds no rotation has a value and is editable, a
//     reference that names none is null and editable, and so is the gravity of
//     a project that states none. Refused for wheel and
//     contact_computation while the project has no contact record, for track_geometry,
//     track_cross_section and the irregularity settings while it has no track, and for
//     spectrum_parameters without a spectrum source. can_remove is true for an instance and for
//     an element other than the world origin and visual axes. Sequence subjects also
//     return sequence_table. A graph returns plot_subject, shared by all rows of its table.
//     attachment is null but for a rigid body, whose attachment is read from
//     the records alone, whatever check would say of them. A joint relates two
//     bodies when its two ends name frames on two different bodies of the
//     project, a body's name being its own frame and a fixed frame being on
//     the body it names; a joint with an end naming no such frame, or with both
//     ends on one body, relates nothing. Bodies related directly or through
//     others form a group: if its joints close a loop, every body of it is
//     conflicting; otherwise, with exactly one free body, that body is free and
//     every other one hangs on the joint on its way to it, whichever end of the
//     record is on it; with none, every body of it is unattached; with more
//     than one, every body of it is conflicting. summary says in one short
//     line how the body is held, naming no element; note what is the matter or
//     why something cannot change; joint is the joint it hangs on, and held_at
//     the frame it is held at, at that joint's other end: a rigid body or a
//     fixed frame. A free body can take a joint; a hanging or unattached body
//     can become free and can take a joint; a conflicting one neither:
//     removing one of its joints repairs it. frames_on_body is what a new
//     joint's end on the body may name, the body and then its fixed frames,
//     and frames_it_can_be_held_at what its other end may name: the world origin,
//     this level's world markers and frames on bodies outside its joint-connected
//     group after its old attachment is removed. Candidate names are
//     relative to the body's model; joint and held_at carry their full selection addresses.
//
//   edit_sequence {sequence: {group, table, index: null}, operation, index, [to], [choice]}
//     Insert, remove or move one row in declaration order as one undo step. Row indices
//     are zero based; insertion precedes the given index and the end index appends.
//     A seam follows two adjacent segments in order, counting the end as the last segment's
//     neighbour. A segment edit that separates the pair removes the seam in the same undo step.
//     A seam indexed beyond the table shifts with insertions and removals before it.
//     Returns the selected subject. A sequence subject in get_properties also receives
//     sequence_table with typed columns, units, row labels and cells, and insert choices.
//   preview_time_value {kind, optional name, property, value, range: null or [start,end], pixel_width}
//     Samples the given draft without looking up or creating an element. A constant returns
//     constant and, if applicable, derivative. A table returns values and visible input nodes
//     as [seconds,value] pairs. Derivative segments keep the outer holds separate from the
//     interior, with the one-sided rates marked at the visible derivative_endpoints.
//   get_plot {subject, range: null or [start,end], samples}
//     Samples the line in the requested station range (null uses the full line), with 2 to 4096
//     samples. Line profiles also include their boundaries. Data plots keep visible extrema within
//     the requested sample count and identify the supplied channels. Returns axes, range, named
//     curves and a bilingual note or null. Invalid geometry or spectrum parameters yield a null
//     plot where that input is needed.
//
//   select_track_irregularity  {library_identifier} selects a library manifest or the tree's empty
//   choice. generate_track_irregularity {spectrum} selects the first spectrum component, keeping
//   existing sampling, placement, seed, frequency bands and transitions.
//   import_irregularity_manifest {manifest, series} uploads a manifest and its named series.
//   import_irregularity_columns {identifier, ...} maps a file and named station/value columns per
//   channel. File arguments carry {name, text}. The model tree describes each command's fields and
//   choices.
//
//   replace_tyre_parameters  {"element_name": "<tyre-road contact address>",
//                             "parameters_path": "<path>"}
//     result: {}
//     Replaces the contact's tyre parameters with those of the parameter file, as one edit.
//     Refused when no tyre-road contact has that address.
//
//   solve_preload  {}
//     result: {"report": [{"title": <title>, "text": "<amount, unit and body>"}, ...]}
//     Finds the nominal force of every translational spring-damper and point-to-point
//     hysteretic spring and the wheel loads that hold the vehicle in its stated pose, or come
//     closest to it, and overwrites the stated ones as one edit. What is set to be kept or has
//     no stiffness stays as stated. The report states the largest linear and the largest
//     angular acceleration left over and their bodies. Refused, changing nothing, when a wheel is
//     left without compressive support or the project cannot be assembled for it.
//   solve_running_start  {"speed_meters_per_second": <number>}
//     result: {}
//     Finds the state in which the vehicle starts to run at the speed and overwrites the stated
//     one as one edit: on rails its velocities and series forces, its pose and target wheel
//     loads staying as stated; on a road its pose, velocities and lateral tyre forces. Nominal
//     forces stay.
//     Refused, changing nothing, when there is no such start or the project cannot be
//     assembled for it. A project that check refuses can still be solved by either command.
//   close_start_on_constraints  {"held_joints": ["<joint address>", ...],
//                                "held_free_bodies": ["<body address>", ...],
//                                "preview": <bool>}
//     result: {"report": [{"title": <title>, "text": "<changes and units>"}, ...]}
//     Moves the stated initial positions and velocities to where the constraints are met,
//     however far that is, and overwrites them as one edit. What is held stays as stated, but
//     for rounding, and all others follow, each change taking the least kinetic energy; where a
//     mechanism closes in more than one way, the one found may not be the one meant. A velocity
//     is fitted as its record states it, at the closed positions. The report has a line for
//     every initial record that changes, a free body having one for its position and one for its
//     orientation: by how much the stated position changes and by how much the stated velocity,
//     with its sign for one number, as a length for several, and as the angle turned for an
//     orientation. A start that check has nothing to tell of is left as it is, and the report
//     says so. With preview true the report is the same and the project stays as it is.
//     Refused, changing nothing, when the model has no constraints, something held is no free
//     body or moving joint of it, or no such start is found; the refusal says what stays open
//     or which held values would have to change.
//     A project that check refuses for its start can be closed this way.
//
//   replace_track_geometry  {"track_geometry_path": "<path>"}
//   replace_track_cross_section  {"track_cross_section_path": "<path>"}
//     result: {}
//     Replaces the selected part of the embedded track in one edit and retains the individual body stations.
//     Requires a track.
//
//   set_property  {"subject": <subject>, "property": "<name>", "value": <value>}
//     result: {"subject": <subject>}, the subject after the edit: an element
//     whose name differs from the one given after a rename.
//     value is required, null included: an explicit null makes a reference
//     that may name none name none. The value is read as the property's value
//     kind, and a value of another shape is refused. The edit is then refused
//     unless the subject exists. The project holds track_geometry and track_cross_section only
//     with a track, and wheel and contact_computation only with a contact record.
//     The property must be editable. Numbers must be finite, including a rotation's three
//     angles. A reference names an element of one of its referenced_kinds or, where optional,
//     none. Coupling terms name distinct revolute or prismatic joints in this model or
//     descendants. At least one coefficient must be nonzero. A refusal identifies the
//     property and counts rows from one.
//     A new name is not empty and taken by no other
//     element of the element's name space. Renaming changes every reference to the element and its
//     group memberships, its initial state and, for a body, its wheel-pair reference and visual
//     parts. References the project already holds and physical plausibility are judged by check.
//     Moving a body's last solid shape restores its default cube in the same edit.
//
//   add_element  {"kind": <element kind>, "name": "<name>",
//                 "properties": {"<property name>": <value>, ...},
//                 "attachment": <attachment choice>}
//     result: {"element": <element>}
//     The optional owner names the instance receiving the element, or the root when omitted.
//     Names in properties and the joint choice are relative to that model.
//     Appends a new element to its kind's records: the record's default value
//     with this name and the given properties, each read and checked as
//     set_property reads and checks it. properties is required and may be
//     empty. Required references and coupling terms must be supplied.
//     It cannot hold the element's own name or a property that is
//     not editable. The name is refused as a rename's would be. contact_carrier
//     and contact_interface need the project to have a contact record. A joint
//     kind is refused: a joint is created only as a rigid body's attachment.
//     visual_axes is refused: axes follow their body. attachment is
//     required for a rigid body and refused for every other kind; a new rigid
//     body is attached as set_attachment attaches one, in the same edit, a
//     joint's end on the body naming the new body and left out of the joint's
//     properties. The properties only a free body has are set once the body
//     is attached, so a body attached by a joint is refused them. A new body has
//     a unit cube and defaults to the mass and inertia of a uniform 1 kg cube.
//
//   set_attachment  {"body": <element>, "attachment": <attachment choice>}
//     result: {"joint": <element> or null}, the joint the body hangs on
//     afterwards, null when it moves freely. An optional note gives a <title>
//     when a change of units affects a coordinate coupling.
//     attachment choice: {"free": true}
//                        or {"joint": {"kind": <joint kind>, "name": "<name>",
//                                      "properties": {"<property name>":
//                                                     <value>, ...}}}
//     Changes how a rigid body is attached, as its attachment allows. Becoming
//     free gives the body an initial pose at the origin with identity rotation; the
//     joint it hung on is removed, and while another element names that joint
//     the change is refused, naming them: remove_element takes such a joint
//     with what names it. Taking a joint creates one of the chosen kind with
//     the name and properties given, read and checked as add_element reads and
//     checks an element's. A new joint starts at its mechanical defaults unless
//     initial coordinates are supplied. Both ends are included: child_frame_name names the body
//     or one of its fixed frames, parent_frame_name a frame of
//     frames_it_can_be_held_at. A free body then no longer moves freely and
//     loses its free-body pose; a body hanging on a joint
//     has that joint removed first, so that the new one may take its name, and
//     every reference to it names the new one, the change being refused,
//     naming the element, when a reference cannot name the new kind. Refused
//     for a conflicting body. A refusal about the joint names the joint as its
//     subject, with the property at fault; any other names the body.
//
//   remove_element  {"element": <element>} or {"subject": {"instance": <address>}}
//     result: {"removed_elements": [<element>, ...]}
//     Removes the element and every element holding a reference to one
//     removed, transitively, with their initial coordinates,
//     display references and group memberships; groups stay. removed_elements lists
//     the selected element and dependent elements in outline order, with full addresses.
//     Removing an instance removes its subtree and dependent connections in ancestor
//     models. A surviving body that loses its last solid shape receives a default cube.
//
//   get_removal_consequences  same request as remove_element
//     result: {"removed_elements": [<element>, ...]}
//     Prepares the removal of the current revision for confirmation. The optional
//     "note" is a <title> shown when the removal restores a default cube.
//
//   set_property, add_element, set_attachment and remove_element are each one
//   edit: one undo step and one revision. After any edit, undo, redo or
//   save_vehicle_project_as an element may be gone, renamed or under another
//   owner, so a client reads the model tree and the outline again.
//
//   undo, redo  {"subject": <selected subject>} (optional)
//     result: {"subject": <subject> or null} when the selection changes, otherwise {}.
//     A renamed object follows its address. Undoing a removal restores its selection
//     when nothing else is selected.
//     Refused when there is nothing to undo or to redo.
//
//   save_vehicle_project
//     result: {}
//     Writes the project, whatever state it is in, to the session's project
//     file, replacing it whole or not at all, and leaves nothing unsaved.
//     Refused when the session has no project file. Publishing an import under a new path
//     advances the revision.
//
//   save_vehicle_project_as  {"directory": "<path>", "name": "<name>"}
//     result: {}
//     Writes the project, its vehicle definition's vehicle_name and
//     mechanical_definition_identifier set to <name>, as the file
//     <name>.orvd_project.json of the directory, replacing a project of that
//     name whole or not at all. Only once it is written do the two names
//     become those of the session's project and of every project its undo and
//     redo history holds: they are the project's identity, not an edit, so
//     can_undo and can_redo stay as they were and no undo or redo brings an
//     earlier identity back. A change of names or manifest path advances the revision once.
//     The session is then associated with that file and nothing is unsaved. A project name is not
//     empty and holds only A-Z, a-z, 0-9, '.', '_' and '-'. A refused save
//     changes nothing and leaves no file half written.
//
//   freeze_project  {"directory": "<new snapshot directory>"}
//     result: {"name": "<project name>", "file": "<absolute snapshot file>",
//              "source_directory": "<associated project directory>" or null,
//              "source_file": "<absolute original project file>" or null}
//     The response revision identifies the frozen project. An unsaved project uses its model
//     name. The first check refusal keeps its location; warnings permit freezing. The new
//     directory contains the project and the imported samples used in that check.
//     The file association, revision and history stay with the live session.
//
//   check
//     result: {"passed": <bool>, "refusals": [<error>, ...], "warnings": [<error>, ...],
//              "coverage_statements": ["<sentence>", ...]}
//     Checks the mechanical model, contact declarations and simulation settings. A
//     faulty project is reported in refusals, never by refusing the command.
//     Refusals and warnings have the same fields as a command error.
//     Only refusals affect whether the check passes.
//     coverage_statements says, in words a user can be shown, what the check
//     covered and what passing means. A mechanically valid revision supplies the preview.
//
//   get_visual_geometry
//     result: {"parts": [<drawing>, ...], "wheel_sections": [{"section": <sizes>,
//              "interfaces": ["<interface address>", ...]}, ...],
//              "problems": ["<message>", ...]}
//     Each part names its element and body, its shape and its local geometry
//     in metres. Solids also name their appearance and, when set, their colour. Each wheel section gives its
//     eight lengths and the interfaces that use it. The drawings follow declaration order
//     and are available independently of a mechanical check.
//
//   get_preview
//     result: {"preview": null} before any mechanical preview is available, otherwise
//     {"preview": {
//       "project_revision": <integer>,
//       "grid_frame": {"rotation": <rotation>, "origin": <vector>, "grid_title": <title>} or null,
//       "path_frames": [{"origin": <vector>, "rotation": <rotation>}, ...],
//       "path_extension_lengths_meters": [before_first_frame, after_last_frame],
//       "swept_sections": [[[lateral, vertical], ...], ...],
//       "section_frames": [] for a shared path, otherwise one full frame path per swept section,
//       "rigid_bodies": [{"element": <element>,
//                         "rotation_drawing_from_body": <rotation>,
//                         "origin_in_drawing_frame_meters": <vector>,
//                         "center_of_mass_in_drawing_frame_meters": <vector>}, ...],
//       "fixed_frames": [{"element": <element>,
//                         "rotation_drawing_from_frame": <rotation>,
//                         "origin_in_drawing_frame_meters": <vector>}, ...],
//       "revolute_joints": [{"element": <element>,
//                            "location_in_drawing_frame_meters": <vector>,
//                            "axis_in_drawing_frame": <vector>}, ...],
//       "ball_rpy_joints": [{"element": <element>,
//                            "location_in_drawing_frame_meters": <vector>}, ...],
//       "weld_joints": [{"element": <element>,
//                        "location_in_drawing_frame_meters": <vector>}, ...],
//       "force_elements": [{"element": <element>, "is_constraint": <bool>,
//                           "reference_end_in_drawing_frame_meters": <vector>,
//                           "opposite_end_in_drawing_frame_meters": <vector>},
//                          ...],
//       "wheels": [{"element": <element>, "wheel_body": <element>,
//                   "datum_in_drawing_frame_meters": <vector>,
//                   "outward_spin_axis_in_drawing_frame": <vector>,
//                   "nominal_rolling_radius_meters": <number>}, ...]}}
//     Every drawing names the element it shows, by kind and name. The force
//     drawings include constraints. A prescribed force has both drawing ends
//     at the application point. Each rigid body, fixed frame, revolute, Ball-RPY
//     and weld joint, force element, spatial constraint and contact interface has one drawing;
//     angle-driven frames, prismatic joints, tyre-road contacts and active
//     torque couples, as well as coordinate couplings, have none.
//     The latest mechanically valid preview. project_revision is the
//     revision it was computed from; when it is below the response's revision,
//     the preview shows an older project. Poses use the world frame. With a line, each free body
//     uses the local track frame at its initial station. The grid uses the frame halfway between
//     the outermost free body stations, or the line start without free bodies. The path extends
//     along its end tangents to reach outlying vehicles. Swept sections are present with
//     wheel-rail settings and a track.
//     A revolute joint's axis is a unit vector.
//     A wheel is drawn for each contact interface of the contact record, in
//     its declaration's interface order; a project without a contact record
//     has no wheels. A wheel's element is its contact interface and its
//     wheel_body the rigid body it turns with: the wheelset body of a rigid
//     wheelset, the wheel's own body when it rotates independently. It is
//     drawn as its nominal rolling circle: the datum is the circle's centre,
//     the outward spin axis a unit vector along the spin axis pointing from
//     the carrier's wheel-profile origin towards the wheel, so the two wheels
//     of a carrier point apart, and the radius the record's nominal rolling
//     radius.
//
// Example
//   > {"id": 7, "command": "set_property",
//      "subject": {"element": {"kind": "rigid_body", "name": "carbody"}},
//      "property": "name", "value": ""}
//   < {"id": 7, "ok": false,
//      "error": {"subject": {"element": {"kind": "rigid_body",
//                                        "name": "carbody"}},
//                "property": "name",
//                "message": "an element's name cannot be empty",
//                "message_zh": null}}

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <expected>
#include <filesystem>
#include <format>
#include <iostream>
#include <nlohmann/json.hpp>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/configuration/load_vehicle_contact_record.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/forces/time_function.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project/vehicle_project_files_in_directory.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "orvd/vehicle_project/visual_definition.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_project_editing/vehicle_project_mechanical_check_report.h"
#include "orvd/vehicle_project_editing/vehicle_project_model_tree_by_domains.h"
#include "orvd/vehicle_project_editing/vehicle_project_preview.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/vehicle_project_editing/vehicle_project_rigid_body_attachments.h"
#include "orvd/vehicle_project_editing/vehicle_project_sequences.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_edit_refusal.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "orvd/vehicle_project_editing/vehicle_project_titles_in_english_and_chinese.h"
#include "reasons_in_chinese.h"

namespace {

using Json = nlohmann::ordered_json;
using orvd::vehicle_project::ElementGroup;
using orvd::vehicle_project::ElementKind;
using orvd::vehicle_project::ElementReference;
using orvd::vehicle_project::SubsystemObjectAddress;
using orvd::vehicle_project::VehicleProject;
using orvd::vehicle_project::VehicleProjectFileLocation;
using orvd::vehicle_project_editing::CurveRowField;
using orvd::vehicle_project_editing::ElementOwnName;
using orvd::vehicle_project_editing::FreeInWorldAttachment;
using orvd::vehicle_project_editing::InstanceSubject;
using orvd::vehicle_project_editing::JointAttachment;
using orvd::vehicle_project_editing::JointLocationDrawing;
using orvd::vehicle_project_editing::MechanicalCheckReport;
using orvd::vehicle_project_editing::ModelTreeChoiceOption;
using orvd::vehicle_project_editing::ModelTreeCreationOffer;
using orvd::vehicle_project_editing::ModelTreeNode;
using orvd::vehicle_project_editing::ProjectSettings;
using orvd::vehicle_project_editing::PropertyDescription;
using orvd::vehicle_project_editing::PropertyOrientation;
using orvd::vehicle_project_editing::PropertyReading;
using orvd::vehicle_project_editing::PropertySubject;
using orvd::vehicle_project_editing::PropertyText;
using orvd::vehicle_project_editing::PropertyToken;
using orvd::vehicle_project_editing::PropertyValue;
using orvd::vehicle_project_editing::PropertyValueKind;
using orvd::vehicle_project_editing::PropertyValuesByName;
using orvd::vehicle_project_editing::ReferencedElementName;
using orvd::vehicle_project_editing::RigidBodyAttachment;
using orvd::vehicle_project_editing::RigidBodyAttachmentChoice;
using orvd::vehicle_project_editing::RigidBodyAttachmentDescription;
using orvd::vehicle_project_editing::ReferenceNumberRows;
using orvd::vehicle_project_editing::SaturatedPiecewiseLinearDamperCurve;
using orvd::vehicle_project_editing::SequenceSubject;
using orvd::vehicle_project_editing::SubjectEditRefusal;
using orvd::vehicle_project_editing::Title;
using orvd::vehicle_project_editing::VehicleProjectEditingSession;
using orvd::vehicle_project_editing::VehicleProjectPreview;

// The protocol writes an element kind as its word
// (vehicle_project_element_kind_records.h), the word a project file uses too.
std::string NameOfElementKind(ElementKind kind) {
    return std::string(orvd::vehicle_project::ElementKindWord(kind));
}

ElementKind ElementKindNamed(std::string_view word) {
    const std::optional<ElementKind> kind = orvd::vehicle_project::FindElementKindWrittenAs(word);
    if (!kind.has_value()) {
        throw std::invalid_argument("'" + std::string(word) + "' is not an element kind");
    }
    return *kind;
}

std::string NameOfValueKind(PropertyValueKind kind) {
    switch (kind) {
        case PropertyValueKind::kNumber:
            return "number";
        case PropertyValueKind::kTimeValue:
            return "time_value";
        case PropertyValueKind::kVector3:
            return "vector3";
        case PropertyValueKind::kRotation:
            return "rotation";
        case PropertyValueKind::kText:
            return "text";
        case PropertyValueKind::kElementName:
            return "element_name";
        case PropertyValueKind::kElementReference:
            return "element_reference";
        case PropertyValueKind::kToken:
            return "token";
        case PropertyValueKind::kReferenceNumberRows:
            return "reference_number_rows";
        case PropertyValueKind::kSaturatedPiecewiseLinearDamperCurve:
            return "saturated_piecewise_linear_damper_curve";
    }
    throw std::logic_error("property value kind " + std::to_string(std::to_underlying(kind)) +
                           " has no protocol name");
}

Json EncodeVector(const Eigen::Vector3d& vector) {
    return Json::array({vector.x(), vector.y(), vector.z()});
}

Json EncodeRotation(const Eigen::Matrix3d& rotation) {
    Json rows = Json::array();
    for (int row = 0; row < 3; ++row) {
        rows.push_back(EncodeVector(rotation.row(row).transpose()));
    }
    return rows;
}

Json EncodeTitle(const auto& title) {
    return Json{{"en", title.en}, {"zh", title.zh}};
}

Json EncodeElement(const ElementReference& element) {
    Json encoded{{"kind", NameOfElementKind(element.kind)}, {"name", element.name}};
    if (orvd::vehicle_project_editing::IsWorldOrigin(element)) {
        encoded["builtin"] = true;
        encoded["title"] = EncodeTitle(orvd::vehicle_project_editing::kWorldOriginTitle);
    }
    return encoded;
}

Json EncodeElements(const std::vector<ElementReference>& elements) {
    Json encoded = Json::array();
    for (const ElementReference& element : elements) {
        encoded.push_back(EncodeElement(element));
    }
    return encoded;
}

// The protocol writes settings as their word (vehicle_project_property_subjects.h).
ProjectSettings ProjectSettingsNamed(std::string_view word) {
    const std::optional<ProjectSettings> settings =
        orvd::vehicle_project_editing::FindProjectSettingsWrittenAs(word);
    if (!settings.has_value()) {
        throw std::invalid_argument("'" + std::string(word) + "' is not a settings word");
    }
    return *settings;
}

Json EncodeSubject(const PropertySubject& subject) {
    if (const auto* instance = std::get_if<InstanceSubject>(&subject))
        return Json{{"instance", instance->path}};
    if (const auto* const element = std::get_if<ElementReference>(&subject)) {
        return Json{{"element", EncodeElement(*element)}};
    }
    if (const auto* row = std::get_if<SequenceSubject>(&subject)) {
        return Json{{"sequence",
                     {{"group", row->group},
                      {"table", row->table},
                      {"index", row->index ? Json(*row->index) : Json(nullptr)}}}};
    }
    return Json{{"settings", std::string(orvd::vehicle_project_editing::ProjectSettingsWord(
                                 std::get<ProjectSettings>(subject)))}};
}

Json EncodeOptionalTitle(const std::optional<Title>& title) {
    return title.has_value() ? EncodeTitle(*title) : Json(nullptr);
}

// One encoding per type a property value holds.
Json EncodeValue(double number) {
    return number;
}
Json EncodeValue(const orvd::forces::TimeValue& input) {
    if (const auto* number = std::get_if<double>(&input)) return *number;
    const auto& curve = std::get<orvd::forces::TimeCurve>(input);
    Json rows = Json::array();
    for (const auto& point : curve.points)
        rows.push_back({{"time_seconds", point.time_seconds}, {"value", point.value}});
    return Json{{"interpolation", orvd::forces::InterpolationWord(curve.interpolation)},
                {"points", std::move(rows)}};
}
Json EncodeValue(const Eigen::Vector3d& vector) {
    return EncodeVector(vector);
}
Json EncodeValue(const PropertyOrientation& orientation) {
    return Json{{"matrix_rows", orientation.matrix.has_value() ? EncodeRotation(*orientation.matrix)
                                                               : Json(nullptr)},
                {"roll_pitch_yaw_radians", orientation.roll_pitch_yaw_radians.has_value()
                                               ? EncodeVector(*orientation.roll_pitch_yaw_radians)
                                               : Json(nullptr)}};
}
Json EncodeValue(const PropertyText& text) {
    return text.text;
}
Json EncodeValue(const ElementOwnName& own_name) {
    return own_name.name;
}
Json EncodeValue(const ReferencedElementName& referenced) {
    return referenced.name.has_value() ? Json(*referenced.name) : Json(nullptr);
}
Json EncodeValue(const PropertyToken& token) {
    return token.token;
}

// A curve, row by row under the property's row fields.
Json EncodeCurve(const SaturatedPiecewiseLinearDamperCurve& curve,
                 std::span<const CurveRowField> row_fields) {
    Json rows = Json::array();
    for (const auto& point : curve) {
        Json row = Json::object();
        for (const CurveRowField& field : row_fields) {
            row[std::string(field.name)] = point.*field.member;
        }
        rows.push_back(std::move(row));
    }
    return rows;
}

Json EncodeValue(const ReferenceNumberRows& terms) {
    Json rows = Json::array();
    for (const auto& term : terms)
        rows.push_back({{"joint_name", term.joint_name}, {"coefficient", term.coefficient}});
    return rows;
}

Json EncodePropertyValue(const std::optional<PropertyValue>& value,
                         const PropertyDescription& description) {
    if (!value.has_value()) {
        return nullptr;
    }
    return std::visit(
        [&description]<typename Held>(const Held& held) {
            if constexpr (std::is_same_v<Held, SaturatedPiecewiseLinearDamperCurve>) {
                return EncodeCurve(held, description.row_fields);
            } else {
                return EncodeValue(held);
            }
        },
        *value);
}

bool IsNumbers(const Json& value, std::size_t count) {
    return value.is_array() && value.size() == count &&
           std::ranges::all_of(value, &Json::is_number);
}

Eigen::Vector3d DecodeVector(const Json& value) {
    return {value[0].get<double>(), value[1].get<double>(), value[2].get<double>()};
}

// The property value a JSON value states, read as the value kind the property
// is described with, or why its shape is not that kind's.
std::expected<PropertyValue, std::string> DecodeTimeValue(
    const Json& value, const std::string& path, bool setting_property) {
    if (value.is_number()) return value.get<double>();
    if (!value.is_object())
        return std::unexpected(path + " must be a finite number or a time curve");
    if (value.contains("constant_value")) {
        if (!setting_property || value.size() != 1)
            return std::unexpected(path + ".constant_value is only valid on its own in set_property");
        if (!value.at("constant_value").is_number())
            return std::unexpected(path + ".constant_value must be a finite JSON number");
        return orvd::forces::TimeValue{value.at("constant_value").get<double>()};
    }

    const auto keys = [](const Json& object, const std::string& where, const char* a,
                         const char* b) -> std::optional<std::string> {
        for (const auto* key : {a, b})
            if (!object.contains(key)) return where + "." + key + " is required";
        for (auto it = object.begin(); it != object.end(); ++it)
            if (it.key() != a && it.key() != b)
                return where + "." + it.key() + " is an unknown key";
        return std::nullopt;
    };
    if (auto error = keys(value, path, "interpolation", "points"))
        return std::unexpected(*error);
    if (!value.at("interpolation").is_string())
        return std::unexpected(path + ".interpolation must be a JSON string");
    const auto word = value.at("interpolation").get<std::string>();
    const auto method = orvd::forces::ParseInterpolationWord(word);
    if (!method)
        return std::unexpected(path + ".interpolation names an unknown interpolation '" + word + "'");
    const auto& points = value.at("points");
    if (!points.is_array()) return std::unexpected(path + ".points must be a JSON array");
    orvd::forces::TimeCurve curve{*method, {}};
    curve.points.reserve(points.size());
    for (const auto& point : points) {
        const auto row = path + " row " + std::to_string(curve.points.size() + 1);
        if (!point.is_object()) return std::unexpected(row + " must be a JSON object");
        if (auto error = keys(point, row, "time_seconds", "value"))
            return std::unexpected(*error);
        for (const auto* key : {"time_seconds", "value"})
            if (!point.at(key).is_number())
                return std::unexpected(row + "." + key + " must be a finite JSON number");
        curve.points.push_back(
            {point.at("time_seconds").get<double>(), point.at("value").get<double>()});
    }
    return orvd::forces::TimeValue{std::move(curve)};
}

std::expected<PropertyValue, std::string> DecodePropertyValue(
    const Json& value, const PropertyDescription& description, const PropertySubject& subject,
    bool setting_property) {
    const std::string property = "'" + std::string(description.name) + "'";
    switch (description.value_kind) {
        case PropertyValueKind::kNumber:
            if (value.is_number()) {
                return value.get<double>();
            }
            return std::unexpected(property + " takes a number");
        case PropertyValueKind::kTimeValue: {
            const auto& element = std::get<ElementReference>(subject);
            const auto path = std::format("property ({}).{}",
                                          orvd::vehicle_project::DescribeElement(element),
                                          description.name);
            return DecodeTimeValue(value, path, setting_property);
        }
        case PropertyValueKind::kVector3:
            if (IsNumbers(value, 3)) {
                return DecodeVector(value);
            }
            return std::unexpected(property + " takes an array of three numbers");
        case PropertyValueKind::kRotation:
            if (value.is_object() && value.size() == 1 &&
                value.contains("roll_pitch_yaw_radians") &&
                IsNumbers(value.at("roll_pitch_yaw_radians"), 3)) {
                return PropertyOrientation{.roll_pitch_yaw_radians =
                                               DecodeVector(value.at("roll_pitch_yaw_radians"))};
            }
            return std::unexpected(property +
                                   " takes {\"roll_pitch_yaw_radians\": [roll, pitch, yaw]} and "
                                   "nothing else");
        case PropertyValueKind::kText:
            if (value.is_string()) {
                return PropertyText{value.get<std::string>()};
            }
            return std::unexpected(property + " takes a string");
        case PropertyValueKind::kElementName:
            if (value.is_string()) {
                return ElementOwnName{value.get<std::string>()};
            }
            return std::unexpected(property + " takes a string");
        case PropertyValueKind::kElementReference:
            if (value.is_string()) {
                return ReferencedElementName{value.get<std::string>()};
            }
            if (value.is_null()) {
                return ReferencedElementName{std::nullopt};
            }
            return std::unexpected(property + " takes a string or null");
        case PropertyValueKind::kToken:
            if (value.is_string()) {
                return PropertyToken{value.get<std::string>()};
            }
            if (description.color_swatches)
                return std::unexpected(property +
                                       " must be 'follow_style' or an RGB string like #1890A4 (#RRGGBB)");
            return std::unexpected(property + " takes a string");
        case PropertyValueKind::kReferenceNumberRows: {
            if (!value.is_array())
                return std::unexpected(property + " takes an array of rows");
            ReferenceNumberRows terms;
            for (const auto& row : value) {
                const auto joint = row.find("joint_name");
                const auto coefficient = row.find("coefficient");
                if (joint == row.end() || !joint->is_string() || coefficient == row.end() ||
                    !coefficient->is_number()) {
                    return std::unexpected(property + " row " + std::to_string(terms.size() + 1) +
                                           " takes a joint name and a numeric coefficient");
                }
                terms.push_back({joint->get<std::string>(), coefficient->get<double>()});
            }
            return terms;
        }
        case PropertyValueKind::kSaturatedPiecewiseLinearDamperCurve: {
            const auto is_row = [&description](const Json& row) {
                return row.is_object() &&
                       std::ranges::all_of(description.row_fields,
                                           [&row](const CurveRowField& field) {
                                               const auto entry = row.find(std::string(field.name));
                                               return entry != row.end() && entry->is_number();
                                           });
            };
            if (!value.is_array() || !std::ranges::all_of(value, is_row)) {
                return std::unexpected(property +
                                       " takes an array of rows, each giving a number for every "
                                       "one of its row fields");
            }
            SaturatedPiecewiseLinearDamperCurve curve;
            for (const Json& row : value) {
                auto& point = curve.emplace_back();
                for (const CurveRowField& field : description.row_fields) {
                    point.*field.member = row.at(std::string(field.name)).get<double>();
                }
            }
            return curve;
        }
    }
    throw std::logic_error("property value kind " +
                           std::to_string(std::to_underlying(description.value_kind)) +
                           " has no decoding");
}

ElementReference DecodeElement(const Json& element) {
    return {ElementKindNamed(element.at("kind").get<std::string>()),
            element.at("name").get<std::string>()};
}

std::size_t NonnegativeInteger(const Json& value, std::string_view label = "a row index") {
    if (!value.is_number_unsigned())
        throw std::invalid_argument(std::string(label) + " must be a non-negative integer");
    return value.get<std::size_t>();
}

orvd::vehicle_project_editing::SequenceEdit DecodeSequenceEdit(const Json& request) {
    using namespace orvd::vehicle_project_editing;
    const auto operation = request.at("operation").get<std::string>();
    if (operation == "insert")
        return InsertSequenceRow{request.at("choice").get<std::string>()};
    if (operation == "remove")
        return RemoveSequenceRow{};
    if (operation == "move")
        return MoveSequenceRow{NonnegativeInteger(request.at("to"))};
    throw std::invalid_argument("unknown sequence operation '" + operation + "'");
}

SequenceSubject DecodeSequence(const Json& sequence) {
    const auto& index = sequence.at("index");
    return {sequence.at("group").get<std::string>(), sequence.at("table").get<std::string>(),
            index.is_null() ? std::nullopt : std::optional{NonnegativeInteger(index)}};
}

PropertySubject DecodeSubject(const Json& subject) {
    if (subject.contains("instance"))
        return InstanceSubject{subject.at("instance").get<std::string>()};
    if (subject.contains("element")) {
        return DecodeElement(subject.at("element"));
    }
    if (subject.contains("sequence"))
        return DecodeSequence(subject.at("sequence"));
    return ProjectSettingsNamed(subject.at("settings").get<std::string>());
}

Json EncodeDescription(const PropertyDescription& description) {
    Json encoded{{"name", std::string(description.name)},
                 {"title", EncodeTitle(description.title)},
                 {"value_kind", NameOfValueKind(description.value_kind)},
                 {"editable", description.editable},
                 {"section", EncodeOptionalTitle(description.section)}};
    if (description.value_kind == PropertyValueKind::kVector3) {
        auto& titles = encoded["component_titles"] = Json::array();
        for (const auto& title : description.component_titles) {
            titles.push_back(EncodeTitle(title));
        }
    }
    if (!description.referenced_kinds.empty()) {
        Json referenced_kinds = Json::array();
        for (const ElementKind kind : description.referenced_kinds) {
            referenced_kinds.push_back(NameOfElementKind(kind));
        }
        encoded["referenced_kinds"] = std::move(referenced_kinds);
        if (description.value_kind == PropertyValueKind::kElementReference)
            encoded["optional"] = description.may_name_none;
    }
    if (description.value_kind == PropertyValueKind::kTimeValue) {
        encoded["constant_title"] = EncodeTitle(Title{"Constant", "常量"});
        encoded["time_title"] = EncodeTitle(Title{"Time (s)", "时间 (s)"});
        if (description.derivative_title)
            encoded["derivative_title"] = EncodeTitle(*description.derivative_title);
    }
    if (description.value_kind == PropertyValueKind::kToken ||
        description.value_kind == PropertyValueKind::kTimeValue) {
        Json choices = Json::array();
        Json titles = Json::object();
        for (std::size_t i = 0; i < description.choices.size(); ++i) {
            const auto token = description.choices[i];
            choices.push_back(std::string(token));
            titles[token] = EncodeTitle(description.choice_titles[i]);
        }
        encoded["choices"] = std::move(choices);
        encoded["choice_titles"] = std::move(titles);
        if (description.color_swatches)
            encoded["color_swatches"] = true;
    }
    if (description.value_kind == PropertyValueKind::kReferenceNumberRows) {
        encoded["row_fields"] = {"joint_name", "coefficient"};
        encoded["row_field_titles"] = {
            {"joint_name", EncodeTitle(Title{"Joint", "铰"})},
            {"coefficient", EncodeTitle(Title{"Coefficient", "系数"})}};
    }
    if (description.value_kind == PropertyValueKind::kSaturatedPiecewiseLinearDamperCurve) {
        Json row_fields = Json::array();
        Json titles = Json::object();
        for (const CurveRowField& field : description.row_fields) {
            row_fields.push_back(std::string(field.name));
            titles[field.name] = EncodeTitle(field.title);
        }
        encoded["row_fields"] = std::move(row_fields);
        encoded["row_field_titles"] = std::move(titles);
    }
    return encoded;
}

Json EncodeGroups(const std::vector<ElementGroup>& groups) {
    Json encoded = Json::array();
    for (const ElementGroup& group : groups) {
        encoded.push_back(Json{{"name", group.name},
                               {"members", EncodeElements(group.members)},
                               {"subgroups", EncodeGroups(group.subgroups)}});
    }
    return encoded;
}

Json EncodeAttachmentDescription(const RigidBodyAttachmentDescription& description) {
    Json joint_kinds = Json::array();
    for (const ElementKind kind : description.joint_kinds) {
        joint_kinds.push_back(NameOfElementKind(kind));
    }
    Json free_only_properties = Json::array();
    for (const std::string_view property_name : description.free_only_properties) {
        free_only_properties.push_back(std::string(property_name));
    }
    return Json{{"title", EncodeTitle(description.title)},
                {"free_title", EncodeTitle(description.free_title)},
                {"joint_title", EncodeTitle(description.joint_title)},
                {"held_at_title", EncodeTitle(description.held_at_title)},
                {"joint_kinds", std::move(joint_kinds)},
                {"body_end_property", std::string(description.body_end_property)},
                {"other_end_property", std::string(description.other_end_property)},
                {"free_only_properties", std::move(free_only_properties)}};
}

Json DescribeModelProperty(const PropertyDescription& property, const VehicleProject& project,
                           const std::string& owner) {
    auto encoded = EncodeDescription(property);
    if (!property.referenced_kinds.empty())
        encoded["candidates"] = EncodeElements(
            orvd::vehicle_project_editing::ReferenceCandidates(project, owner, property));
    return encoded;
}

Json DescribeElementKinds(orvd::vehicle_project::InitialStateReferenceFrame frame, bool definition,
                          const VehicleProject& project, const std::string& owner) {
    Json kinds = Json::array();
    for (const ElementKind kind : orvd::vehicle_project::kElementKinds) {
        Json properties = Json::array();
        for (const PropertyDescription& description :
             orvd::vehicle_project_editing::DescribeElementProperties(kind, frame)) {
            properties.push_back(DescribeModelProperty(description, project, owner));
        }
        Json description{
            {"kind", NameOfElementKind(kind)},
            {"title", EncodeTitle(orvd::vehicle_project_editing::ElementKindTitle(kind))},
            {"attachment", kind == ElementKind::kRigidBody
                               ? EncodeAttachmentDescription(
                                     orvd::vehicle_project_editing::DescribeRigidBodyAttachment())
                               : Json(nullptr)},
            {"properties", std::move(properties)}};
        if (kind == ElementKind::kRigidBody)
            description["attachment"]["frames_it_can_be_held_at"] =
                EncodeElements(orvd::vehicle_project_editing::FrameCandidates(
                    project, owner, orvd::configuration::FrameUse::kJointParent));
        if (const auto link = orvd::vehicle_project_editing::ElementPropertyLink(kind);
            !definition && link) {
            description["link"] =
                {{"title", EncodeTitle(link->title)}, {"subject", EncodeSubject(link->subject)}};
        }
        kinds.push_back(std::move(description));
    }
    return Json{{"element_kinds", std::move(kinds)}};
}

Json EncodeAttachment(const RigidBodyAttachment& attachment) {
    return Json{
        {"summary", EncodeTitle(attachment.summary)},
        {"note", EncodeOptionalTitle(attachment.note)},
        {"joint", attachment.joint.has_value() ? EncodeElement(*attachment.joint) : Json(nullptr)},
        {"held_at",
         attachment.held_at.has_value() ? EncodeElement(*attachment.held_at) : Json(nullptr)},
        {"can_become_free", attachment.can_become_free},
        {"can_take_joint", attachment.can_take_joint},
        {"frames_on_body", EncodeElements(attachment.frames_on_body)},
        {"frames_it_can_be_held_at", EncodeElements(attachment.frames_it_can_be_held_at)}};
}

Json EncodeOutline(const VehicleProject& project) {
    Json elements = Json::array();
    for (const ElementKind kind : orvd::vehicle_project::kElementKinds) {
        for (const std::string& name :
             orvd::vehicle_project_editing::CollectElementNames(project, kind)) {
            elements.push_back(EncodeElement({kind, name}));
        }
    }
    return Json{
        {"vehicle_name", project.vehicle_definition.vehicle_name},
        {"elements", std::move(elements)},
        {"element_groups", EncodeGroups(project.element_groups)},
        {"contact_record_present", project.contact_record.has_value()}};
}

Json EncodeCreationOffer(const ModelTreeCreationOffer& offer) {
    Json fixed_properties = Json::object();
    for (const auto& [property_name, value] : offer.fixed_properties) {
        fixed_properties[property_name] = EncodePropertyValue(
            value,
            *orvd::vehicle_project_editing::DescribeElementProperty(offer.kind, property_name)
                 .value());
    }
    return Json{{"kind", NameOfElementKind(offer.kind)},
                {"fixed_properties", std::move(fixed_properties)}};
}

std::vector<ModelTreeChoiceOption> ListJsonAssets(const std::filesystem::path& directory) {
    std::vector<ModelTreeChoiceOption> options;
    for (const auto& entry :
         std::filesystem::directory_iterator(std::filesystem::absolute(directory))) {
        const auto& path = entry.path();
        if (entry.is_regular_file() && path.extension() == ".json") {
            options.push_back({path.stem().string(), path.string()});
        }
    }
    std::ranges::sort(options, {}, &ModelTreeChoiceOption::label);
    return options;
}

Json EncodeChoiceOptions(const std::vector<ModelTreeChoiceOption>& options) {
    Json listed = Json::array();
    for (const auto& option : options) {
        listed.push_back({{"label", option.label}, {"value", option.value}});
    }
    return listed;
}

std::vector<ModelTreeChoiceOption> ListTyreProperties(const std::filesystem::path& vehicles) {
    std::vector<ModelTreeChoiceOption> options;
    if (std::filesystem::is_directory(vehicles)) {
        for (const auto& vehicle : std::filesystem::directory_iterator(vehicles)) {
            const auto directory = vehicle.path() / "tyre_properties";
            if (!std::filesystem::is_directory(directory)) continue;
            for (auto option : ListJsonAssets(directory)) {
                option.label = std::filesystem::path(option.value).lexically_relative(vehicles).generic_string();
                options.push_back(std::move(option));
            }
        }
    }
    std::ranges::sort(options, {}, &ModelTreeChoiceOption::label);
    return options;
}

Json EncodePanelAction(const orvd::vehicle_project_editing::ModelTreeChoiceAction& action) {
    return {{"command", action.command}, {"title", EncodeTitle(action.title)},
            {"parameter", action.parameter}, {"options", EncodeChoiceOptions(action.options)}};
}

Json EncodePanelAction(const orvd::vehicle_project_editing::ModelTreeFormAction& action) {
    Json fields = Json::array();
    for (const auto& field : action.fields)
        fields.push_back({{"name", field.name}, {"title", EncodeTitle(field.title)},
                          {"kind", field.kind}, {"required", field.required},
                          {"accept", field.accept},
                          {"options", EncodeChoiceOptions(field.options)}});
    return {{"command", action.command}, {"title", EncodeTitle(action.title)},
            {"note", EncodeOptionalTitle(action.note)}, {"fields", std::move(fields)},
            {"keeps", action.keeps}, {"previews", action.previews}};
}

Json EncodeModelTreeNode(const ModelTreeNode& node, const std::string& owner = {}) {
    Json creates = Json::array();
    for (const ModelTreeCreationOffer& offer : node.creates) {
        creates.push_back(EncodeCreationOffer(offer));
    }
    const auto* instance = node.subject ? std::get_if<InstanceSubject>(&*node.subject) : nullptr;
    Json children = Json::array();
    for (const ModelTreeNode& child : node.children) {
        children.push_back(EncodeModelTreeNode(child, instance ? instance->path : owner));
    }
    Json actions = Json::array();
    for (const auto& action : node.actions)
        actions.push_back(std::visit([](const auto& held) { return EncodePanelAction(held); }, action));
    Json encoded{
        {"key", node.key},
        {"title", EncodeOptionalTitle(node.title)},
        {"subject", node.subject.has_value() ? EncodeSubject(*node.subject) : Json(nullptr)},
        {"provided", node.provided},
        {"note", EncodeOptionalTitle(node.note)},
        {"creates", std::move(creates)},
        {"attaches", EncodeElements(node.attaches)},
        {"actions", std::move(actions)},
        {"children", std::move(children)}};
    if (node.adds_subsystem)
        encoded["can_add_instance"] = true;
    if (!owner.empty() && (!node.creates.empty() || node.adds_subsystem))
        encoded["owner"] = owner;
    return encoded;
}

struct AssetCatalogue {
    std::filesystem::path data_root, examples_root;
    std::vector<ModelTreeChoiceOption> geometries, cross_sections, irregularities, tyre_properties;
};

Json ListDefinitions(const Json& request) {
    namespace fs = std::filesystem;
    using namespace orvd::vehicle_project;
    const auto directory = fs::absolute(request.at("directory").get<std::string>());
    Json projects = Json::array();
    for (const auto& name : ListVehicleProjectNames(directory))
        projects.push_back({{"name", name}, {"file", VehicleProjectFilePath({directory, name}).string()}});
    return {{"projects", std::move(projects)}};
}

Json EncodeModelTree(const VehicleProject& project, const AssetCatalogue& assets,
                     bool model_only) {
    Json nodes = Json::array();
    for (const ModelTreeNode& node : orvd::vehicle_project_editing::DescribeModelTree(
             project, assets.geometries, assets.cross_sections, assets.irregularities, model_only,
             assets.tyre_properties)) {
        nodes.push_back(EncodeModelTreeNode(node));
    }
    return Json{{"nodes", std::move(nodes)}};
}

Json EncodeLocatedMessage(const std::optional<PropertySubject>& subject,
                          const std::optional<std::string>& property, std::string_view message) {
    const auto chinese = orvd::vehicle_modeling_service::ReasonInChinese(message);
    return Json{{"subject", subject ? EncodeSubject(*subject) : Json(nullptr)},
                {"property", property ? Json(*property) : Json(nullptr)},
                {"message", std::string(message)},
                {"message_zh", chinese ? Json(*chinese) : Json(nullptr)}};
}

Json EncodeCheckReport(const MechanicalCheckReport& report) {
    const auto encode = [](const auto& messages) {
        Json entries = Json::array();
        for (const auto& message : messages)
            entries.push_back(
                EncodeLocatedMessage(message.subject, message.property_name, message.reason));
        return entries;
    };
    return Json{{"passed", report.refusals.empty()},
                {"refusals", encode(report.refusals)},
                {"warnings", encode(report.warnings)},
                {"coverage_statements", report.coverage_statements}};
}

// Every drawing names its element by kind and name, the kind being the one its
// list implies: names are shared across kinds, so a name alone cannot say
// which element a drawing shows.
Json EncodeJointLocations(ElementKind kind, const std::vector<JointLocationDrawing>& joints) {
    Json encoded = Json::array();
    for (const JointLocationDrawing& joint : joints) {
        encoded.push_back(Json{{"element", EncodeElement({kind, joint.joint_name})},
                               {"location_in_drawing_frame_meters",
                                EncodeVector(joint.location_in_drawing_frame_meters)}});
    }
    return encoded;
}

Json EncodePreview(const std::optional<VehicleProjectPreview>& preview) {
    if (!preview.has_value()) {
        return nullptr;
    }
    Json frames = Json::array();
    for (const auto& pose : preview->path_frames) {
        frames.push_back({{"origin", EncodeVector(pose.origin_in_inertial_meters())},
                          {"rotation", EncodeRotation(pose.rotation_inertial_from_track())}});
    }
    Json paths = Json::array();
    for (const auto& section : preview->section_frames) {
        auto path = Json::array();
        for (const auto& pose : section)
            path.push_back({{"origin", EncodeVector(pose.origin)},
                            {"rotation", EncodeRotation(pose.rotation)}});
        paths.push_back(std::move(path));
    }
    Json rigid_bodies = Json::array();
    for (const auto& body : preview->rigid_bodies) {
        rigid_bodies.push_back(Json{
            {"element", EncodeElement({ElementKind::kRigidBody, body.body_name})},
            {"rotation_drawing_from_body", EncodeRotation(body.rotation_drawing_from_body)},
            {"origin_in_drawing_frame_meters", EncodeVector(body.origin_in_drawing_frame_meters)},
            {"center_of_mass_in_drawing_frame_meters", EncodeVector(body.center_of_mass_in_drawing_frame_meters)}});
    }
    Json fixed_frames = Json::array();
    for (const auto& frame : preview->fixed_frames) {
        fixed_frames.push_back(
            Json{{"element", EncodeElement({ElementKind::kFixedFrame, frame.frame_name})},
                 {"rotation_drawing_from_frame", EncodeRotation(frame.rotation_drawing_from_frame)},
                 {"origin_in_drawing_frame_meters",
                  EncodeVector(frame.origin_in_drawing_frame_meters)}});
    }
    Json revolute_joints = Json::array();
    for (const auto& joint : preview->revolute_joints) {
        revolute_joints.push_back(
            Json{{"element", EncodeElement({ElementKind::kRevoluteJoint, joint.joint_name})},
                 {"location_in_drawing_frame_meters",
                  EncodeVector(joint.location_in_drawing_frame_meters)},
                 {"axis_in_drawing_frame", EncodeVector(joint.axis_in_drawing_frame)}});
    }
    Json force_elements = Json::array();
    for (const auto& element : preview->force_elements) {
        force_elements.push_back(
            Json{{"element", EncodeElement(element.element)},
                 {"is_constraint", !orvd::vehicle_project::IsForceElementKind(element.element.kind)},
                 {"reference_end_in_drawing_frame_meters",
                  EncodeVector(element.reference_end_in_drawing_frame_meters)},
                 {"opposite_end_in_drawing_frame_meters",
                  EncodeVector(element.opposite_end_in_drawing_frame_meters)}});
    }
    Json wheels = Json::array();
    for (const auto& wheel : preview->wheels) {
        wheels.push_back(Json{
            {"element", EncodeElement({ElementKind::kContactInterface, wheel.interface_name})},
            {"wheel_body", EncodeElement({ElementKind::kRigidBody, wheel.wheel_body_name})},
            {"datum_in_drawing_frame_meters", EncodeVector(wheel.datum_in_drawing_frame_meters)},
            {"outward_spin_axis_in_drawing_frame",
             EncodeVector(wheel.outward_spin_axis_in_drawing_frame)},
            {"nominal_rolling_radius_meters", wheel.nominal_rolling_radius_meters}});
    }
    return Json{
        {"project_revision", preview->project_revision},
        {"grid_frame",
         preview->grid_frame
             ? Json{{"rotation",
                     EncodeRotation(preview->grid_frame->rotation_inertial_from_track())},
                    {"origin", EncodeVector(preview->grid_frame->origin_in_inertial_meters())},
                    {"grid_title", {{"en", "Grid: track frame"}, {"zh", "网格：线路坐标系"}}}}
             : Json(nullptr)},
        {"path_frames", std::move(frames)},
        {"path_extension_lengths_meters", preview->path_extension_lengths_meters},
        {"swept_sections", preview->swept_sections},
        {"section_frames", std::move(paths)},
        {"rigid_bodies", std::move(rigid_bodies)},
        {"fixed_frames", std::move(fixed_frames)},
        {"revolute_joints", std::move(revolute_joints)},
        {"ball_rpy_joints",
         EncodeJointLocations(ElementKind::kBallRpyJoint, preview->ball_rpy_joints)},
        {"weld_joints", EncodeJointLocations(ElementKind::kWeldJoint, preview->weld_joints)},
        {"force_elements", std::move(force_elements)},
        {"wheels", std::move(wheels)}};
}

Json Accepted(const Json& id, const VehicleProjectEditingSession& session, Json result) {
    return Json{{"id", id},
                {"ok", true},
                {"revision", session.revision()},
                {"can_undo", session.can_undo()},
                {"can_redo", session.can_redo()},
                {"has_unsaved_changes", session.has_unsaved_changes()},
                {"result", std::move(result)}};
}

Json PreloadReport(const orvd::vehicle_project_editing::LargestRemainingAccelerations& largest) {
    const auto& [linear, angular] = largest;
    return Json::array(
        {{{"title", {{"en", "Largest remaining linear acceleration"}, {"zh", "最大剩余平动加速度"}}},
          {"text", std::format("{:.3g} m/s², {}", linear.magnitude, linear.body_name)}},
         {{"title", {{"en", "Largest remaining angular acceleration"}, {"zh", "最大剩余转动加速度"}}},
          {"text", std::format("{:.3g} rad/s², {}", angular.magnitude, angular.body_name)}}});
}

Json StartChangeReport(const std::vector<orvd::configuration::StartChange>& changes) {
    using enum orvd::multibody_model::MechanicalCoordinateKind;
    const auto line = [](std::string en, std::string zh, std::string text) {
        return Json{{"title", {{"en", std::move(en)}, {"zh", std::move(zh)}}},
                    {"text", std::move(text)}};
    };
    if (changes.empty())
        return Json::array({line("Initial positions and velocities", "初始位置和速度",
                                 "already meet the constraints 已满足约束")});
    Json report = Json::array();
    for (const auto& change : changes) {
        const auto kind = change.coordinates;
        const bool of_body = kind == kFreeQuaternion || kind == kFreeTranslation;
        const std::string_view unit = kind == kPrismatic || kind == kFreeTranslation ? "m" : "rad";
        // The address is shown once, with the English.
        const auto [part_en, part_zh] =
            !of_body ? std::pair{"", "铰"}
                     : kind == kFreeQuaternion ? std::pair{", orientation", "刚体姿态"}
                                               : std::pair{", position", "刚体位置"};
        // One coordinate has a sign; of several, the length of the change is stated.
        const std::string_view pattern = kind == kRevolute || kind == kPrismatic
                                             ? "Δq {:+.6g} {}, Δv {:+.6g} {}/s"
                                             : "|Δq| {:.6g} {}, |Δv| {:.6g} {}/s";
        report.push_back(line(
            (of_body ? "Body " : "Joint ") + change.address + part_en, part_zh,
            std::vformat(pattern, std::make_format_args(change.position_change, unit,
                                                        change.velocity_change, unit))));
    }
    return report;
}

// The answer of a command accepted while nothing is open, which has no
// session to describe.
Json AcceptedWithNothingOpen(const Json& id, Json result) {
    return Json{{"id", id},
                {"ok", true},
                {"revision", nullptr},
                {"can_undo", nullptr},
                {"can_redo", nullptr},
                {"has_unsaved_changes", nullptr},
                {"result", std::move(result)}};
}

Json AcceptedWhetherOrNotOpen(const Json& id,
                              const VehicleProjectEditingSession* session, Json result) {
    return session ? Accepted(id, *session, std::move(result))
                               : AcceptedWithNothingOpen(id, std::move(result));
}

Json Refused(const Json& id, const std::optional<PropertySubject>& subject,
             const std::optional<std::string>& property, std::string_view message) {
    return Json{
        {"id", id}, {"ok", false}, {"error", EncodeLocatedMessage(subject, property, message)}};
}

Json RefusedEdit(const Json& id, const SubjectEditRefusal& refusal) {
    return Refused(id, refusal.subject, refusal.property_name, refusal.reason);
}

VehicleProjectEditingSession OpenVehicle(const Json& request,
                                         const std::filesystem::path& data_root) {
    VehicleProject project{
        .vehicle_definition = orvd::configuration::LoadVehicleDefinitionFromJsonFile(
            request.at("vehicle_definition_path").get<std::string>()),
        .contact_record =
            orvd::vehicle_project::ProjectContactRecord{
                orvd::configuration::LoadVehicleContactRecordFromJsonFile(
                    request.at("contact_record_path").get<std::string>(), data_root)},
        .track =
            orvd::vehicle_project::ProjectTrack{
                orvd::configuration::LoadTrackGeometryRecordFromJsonFile(
                    request.at("track_geometry_path").get<std::string>()),
                orvd::configuration::LoadTrackCrossSectionFromJsonFile(
                    request.at("track_cross_section_path").get<std::string>())},
        .simulation = orvd::configuration::ReadSimulationSettings(
            request.at("simulation_settings_path").get<std::string>())};
    orvd::vehicle_project::ImportInitialState(
        project, orvd::configuration::LoadResolvedStartupStateFromJsonFile(
                     request.at("startup_state_path").get<std::string>()));
    if (const Json& visual_definition_path = request.at("visual_definition_path");
        !visual_definition_path.is_null()) {
        project.visual_definition = orvd::vehicle_project::ReadVisualDefinitionFromFile(
            visual_definition_path.get<std::string>());
    }
    return VehicleProjectEditingSession(std::move(project), data_root);
}

VehicleProjectFileLocation DecodeVehicleProjectFileLocation(const Json& request) {
    return {.directory = request.at("directory").get<std::string>(),
            .name = request.at("name").get<std::string>()};
}

VehicleProjectEditingSession OpenVehicleProject(const Json& request, const AssetCatalogue& assets) {
    const auto location = request.contains("file") ? std::nullopt :
        std::optional{DecodeVehicleProjectFileLocation(request)};
    const auto file = location ? VehicleProjectFilePath(*location) :
        std::filesystem::absolute(request.at("file").get<std::string>());
    auto document = orvd::vehicle_project::ReadProjectDocument(file, assets.data_root, assets.examples_root);
    if (location && document.run)
        return VehicleProjectEditingSession(EditableProject(std::move(document)), *location, assets.data_root);
    return VehicleProjectEditingSession(std::move(document), file, assets.data_root);
}

// A new project: the template's, read as a project file is read, in a session
// with no project file, so that the template is never written.
VehicleProjectEditingSession NewProjectFromTemplate(const Json& request,
                                                    const std::filesystem::path& data_root) {
    return VehicleProjectEditingSession::OpenTemplate(DecodeVehicleProjectFileLocation(request),
                                                      data_root);
}

Json SourceFile(const VehicleProjectEditingSession& session) {
    if (session.source_file())
        return {{"source_file", session.source_file()->string()}, {"model_only", session.model_only()}};
    return Json::object();
}

Json GetSession(const Json& id, const VehicleProjectEditingSession* session) {
    if (!session)
        return AcceptedWithNothingOpen(id, Json{{"open", false}});
    const auto& file = session->associated_file();
    auto result = SourceFile(*session);
    result["open"] = true;
    result["vehicle_project_file"] = file ? Json{{"directory", file->directory.string()},
                                                  {"name", file->name}} : Json(nullptr);
    return Accepted(id, *session, std::move(result));
}

Json ListVehicleProjects(const Json& id, const Json& request,
                         const VehicleProjectEditingSession* session) {
    return AcceptedWhetherOrNotOpen(
        id, session,
        Json{{"vehicle_projects", orvd::vehicle_project::ListVehicleProjectNames(
                                      request.at("directory").get<std::string>())}});
}

Json EncodePart(const orvd::vehicle_project::VisualBox& box) {
    return Json{{"shape", "box"},
                {"center_in_body_frame_meters", EncodeVector(box.center_in_body_frame_meters)},
                {"size_meters", EncodeVector(box.size_meters)},
                {"corner_radius_meters", box.corner_radius_meters.value_or(0.0)}};
}

Json EncodePart(const orvd::vehicle_project::VisualCylinder& cylinder) {
    return Json{{"shape", "cylinder"},
                {"start_in_body_frame_meters", EncodeVector(cylinder.start_in_body_frame_meters)},
                {"end_in_body_frame_meters", EncodeVector(cylinder.end_in_body_frame_meters)},
                {"radius_meters", cylinder.radius_meters}};
}

Json EncodePart(const orvd::vehicle_project::VisualSphere& sphere) {
    return Json{{"shape", "sphere"},
                {"center_in_body_frame_meters", EncodeVector(sphere.center_in_body_frame_meters)},
                {"radius_meters", sphere.radius_meters}};
}

Json EncodePart(const orvd::vehicle_project::VisualAxes& axes) {
    return Json{{"shape", "axes"},
                {"origin_in_body_frame_meters", EncodeVector(axes.origin_in_body_frame_meters)},
                {"length_meters", axes.length_meters}};
}

Json EncodeWheelSection(const orvd::vehicle_project::VisualWheelSection& wheel) {
    return Json{{"width_meters", wheel.width_meters},
                {"back_face_offset_meters", wheel.back_face_offset_meters},
                {"flange_height_meters", wheel.flange_height_meters},
                {"flange_thickness_meters", wheel.flange_thickness_meters},
                {"rim_depth_meters", wheel.rim_depth_meters},
                {"web_thickness_meters", wheel.web_thickness_meters},
                {"hub_radius_meters", wheel.hub_radius_meters},
                {"hub_length_meters", wheel.hub_length_meters}};
}

Json EncodeVisualGeometry(const VehicleProject& project) {
    const auto model = orvd::vehicle_project::ProjectModel(project);
    const auto visuals = orvd::vehicle_project::CollectProjectVisuals(model);
    Json parts = Json::array(), sections = Json::array(), problems = Json::array();
    for (const auto& [path, definition] : visuals.instances) {
        const auto address = [&](const std::string& local) {
            return orvd::vehicle_project::SubsystemObjectAddress(path, local);
        };
        orvd::vehicle_project::VisitVisualPartsInOrder(*definition.visual_definition, [&](const auto& part) {
            try {
                orvd::vehicle_project::RequireValidVisualPart(part);
            } catch (const std::invalid_argument& reason) {
                problems.push_back(path.empty() ? reason.what() : path + ": " + reason.what());
                return;
            }
            if (std::ranges::none_of(definition.vehicle_definition.rigid_bodies,
                                     [&](const auto& body) { return body.name == part.body_name; })) {
                problems.push_back("visual part '" + address(part.name) + "' names unknown rigid body '" +
                                   address(part.body_name) + "'");
                return;
            }
            Json drawing = EncodePart(part);
            if constexpr (requires { part.appearance; }) {
                drawing["appearance"] = part.appearance;
                if (part.color)
                    drawing["color"] = *part.color;
            }
            drawing["element"] = EncodeElement({orvd::vehicle_project::VisualPartKind(part), address(part.name)});
            drawing["body"] = EncodeElement({ElementKind::kRigidBody, address(part.body_name)});
            parts.push_back(std::move(drawing));
        });
    }
    for (const auto& [definition, interfaces] : visuals.wheel_sections) {
        const auto& section = *definition.visual_definition->wheel_section;
        try {
            orvd::vehicle_project::RequireValidVisualWheelSection(section);
            sections.push_back({{"section", EncodeWheelSection(section)}, {"interfaces", interfaces}});
        } catch (const std::invalid_argument& reason) {
            problems.push_back(reason.what());
        }
    }
    return Json{{"parts", std::move(parts)}, {"wheel_sections", std::move(sections)},
                {"problems", std::move(problems)}};
}

Json EncodeSequenceTable(const VehicleProject& project, SequenceSubject table) {
    table.index.reset();
    const auto data = orvd::vehicle_project_editing::ReadSequenceTable(project, table);
    Json columns = Json::array(), rows = Json::array(), choices = Json::array();
    for (const auto& column : data.columns) {
        auto encoded = EncodeDescription(column.property);
        encoded["unit"] = column.unit;
        columns.push_back(std::move(encoded));
    }
    for (std::size_t i = 0; i < data.rows.size(); ++i) {
        auto row = table;
        row.index = i;
        Json cells = Json::array();
        for (std::size_t j = 0; j < data.columns.size(); ++j)
            cells.push_back(EncodePropertyValue(data.rows[i].cells[j], data.columns[j].property));
        rows.push_back({{"subject", EncodeSubject(row)},
                        {"label", data.rows[i].label},
                        {"cells", std::move(cells)}});
    }
    for (const auto& [value, title] : data.insert_choices)
        choices.push_back({{"value", value}, {"title", EncodeTitle(title)}});
    return {{"subject", EncodeSubject(table)},
            {"title", EncodeTitle(data.title)},
            {"columns", std::move(columns)},
            {"rows", std::move(rows)},
            {"insert_choices", std::move(choices)}};
}

Json PreviewTimeValue(const Json& id, const Json& request,
                      const VehicleProjectEditingSession& session) {
    const ElementReference element{ElementKindNamed(request.at("kind").get<std::string>()),
                                   request.value("name", std::string{})};
    const auto name = request.at("property").get<std::string>();
    const auto property = orvd::vehicle_project_editing::DescribeElementProperty(element.kind, name);
    if (!property) return Refused(id, element, name, property.error());
    if ((*property)->value_kind != PropertyValueKind::kTimeValue)
        return Refused(id, element, name, "'" + name + "' is not a time input");
    auto value = DecodePropertyValue(request.at("value"), **property, element, false);
    if (!value) return Refused(id, element, name, value.error());

    std::optional<std::array<double, 2>> range;
    if (!request.at("range").is_null()) {
        if (!IsNumbers(request.at("range"), 2))
            return Refused(id, element, name, "a time plot needs an increasing finite range");
        range = request.at("range").get<std::array<double, 2>>();
    }
    const bool with_derivative = (*property)->derivative_title.has_value();
    const auto* number = std::get_if<double>(&*value);
    try {
        const auto result = orvd::vehicle_project_editing::PreviewTimeValue(
            number ? orvd::forces::TimeValue{*number} : std::get<orvd::forces::TimeValue>(std::move(*value)),
            orvd::vehicle_project::DescribeElement(element) + "." + name, with_derivative, range,
            NonnegativeInteger(request.at("pixel_width"), "time plot width"));
        if (const auto* constant = std::get_if<orvd::forces::TimeFunctionSample>(&result)) {
            Json reading{{"constant", constant->value}};
            if (with_derivative) reading["derivative"] = constant->derivative_per_second;
            return Accepted(id, session, std::move(reading));
        }
        const auto& plot = std::get<orvd::vehicle_project_editing::TimeCurvePlot>(result);
        return Accepted(id, session, {{"values", plot.values}, {"nodes", plot.nodes},
                                      {"derivative_segments", plot.derivative_segments},
                                      {"derivative_endpoints", plot.derivative_endpoints}});
    } catch (const std::invalid_argument& refusal) {
        return Refused(id, element, name, refusal.what());
    }
}

Json GetPlot(const Json& id, const Json& request, VehicleProjectEditingSession& session) {
    const auto subject = DecodeSubject(request.at("subject"));
    std::optional<std::array<double, 2>> range;
    if (!request.at("range").is_null()) {
        if (!IsNumbers(request.at("range"), 2))
            throw std::invalid_argument("plot range takes two numbers");
        range = request.at("range").get<std::array<double, 2>>();
    }
    const auto plot =
        session.ReadPlot(subject, range, NonnegativeInteger(request.at("samples"), "plot samples"));
    if (!plot)
        return Accepted(id, session, {{"plot", nullptr}});
    const auto axis = [](const auto& a) {
        return Json{{"title", EncodeTitle(a.title)}, {"unit", a.unit}, {"value_kind", "number"}};
    };
    Json curves = Json::array();
    for (const auto& curve : plot->curves)
        curves.push_back({{"title", EncodeTitle(curve.title)}, {"points", curve.points}});
    Json drawing{{"horizontal", axis(plot->horizontal)}, {"vertical", axis(plot->vertical)},
                 {"parameter", axis(plot->parameter)},   {"range", plot->range},
                 {"equal_scale", plot->equal_scale},     {"curves", std::move(curves)}};
    drawing["note"] = EncodeOptionalTitle(plot->note);
    return Accepted(id, session, {{"plot", std::move(drawing)}});
}

Json GetProperties(const Json& id, const Json& request,
                   const VehicleProjectEditingSession& session) {
    const PropertySubject subject = DecodeSubject(request.at("subject"));
    std::vector<PropertyReading> readings;
    try {
        readings = orvd::vehicle_project_editing::ReadSubjectProperties(session.project(), subject);
    } catch (const std::invalid_argument& refusal) {
        return Refused(id, subject, std::nullopt, refusal.what());
    }
    Json properties = Json::array();
    const auto* const element = std::get_if<ElementReference>(&subject);
    const auto scope = element && element->name.contains('/') ?
        element->name.substr(0, element->name.rfind('/')) : std::string{};
    for (const PropertyReading& reading : readings) {
        Json property = DescribeModelProperty(reading.description, session.project(), scope);
        property["value"] = EncodePropertyValue(reading.value, reading.description);
        properties.push_back(std::move(property));
    }
    Json result{{"properties", std::move(properties)},
                {"can_remove", orvd::vehicle_project_editing::CanRemoveSubject(subject)},
                {"attachment",
                 element && element->kind == ElementKind::kRigidBody
                     ? EncodeAttachment(orvd::vehicle_project_editing::ReadRigidBodyAttachment(
                           session.project(), element->name))
                     : Json(nullptr)}};
    if (const auto plot = orvd::vehicle_project_editing::PlotSubjectFor(subject))
        result["plot_subject"] = EncodeSubject(*plot);
    if (const auto* row = std::get_if<SequenceSubject>(&subject))
        result["sequence_table"] = EncodeSequenceTable(session.project(), *row);
    return Accepted(id, session, std::move(result));
}

// The value given for the property `described`, read as the value kind the
// property is described with, or why the property or its value is not one.
std::expected<PropertyValue, std::string> DecodeGivenValue(
    const std::expected<const PropertyDescription*, std::string>& described, const Json& value,
    const PropertySubject& subject, bool setting_property) {
    if (!described.has_value()) {
        return std::unexpected(described.error());
    }
    return DecodePropertyValue(value, **described, subject, setting_property);
}

Json SetProperty(const Json& id, const Json& request, VehicleProjectEditingSession& session) {
    const PropertySubject subject = DecodeSubject(request.at("subject"));
    const std::string property_name = request.at("property").get<std::string>();
    const auto value = DecodeGivenValue(
        orvd::vehicle_project_editing::DescribeSubjectProperty(subject, property_name),
        request.at("value"), subject, true);
    if (!value.has_value()) {
        return Refused(id, subject, property_name, value.error());
    }
    const auto edited = session.SetSubjectProperty(subject, property_name, *value);
    if (!edited.has_value()) {
        return RefusedEdit(id, edited.error());
    }
    return Accepted(id, session, Json{{"subject", EncodeSubject(*edited)}});
}

// The properties given for `element`, each read as the value kind its kind's
// property is described with, or the refusal of the first that cannot be.
std::expected<PropertyValuesByName, SubjectEditRefusal> DecodeGivenProperties(
    const ElementReference& element, const Json& given) {
    if (!given.is_object()) {
        return std::unexpected(
            SubjectEditRefusal{element, std::nullopt,
                               "properties must be an object of property values by property name"});
    }
    PropertyValuesByName properties;
    for (const auto& [property_name, given_value] : given.items()) {
        std::expected<PropertyValue, std::string> value = DecodeGivenValue(
            orvd::vehicle_project_editing::DescribeElementProperty(element.kind, property_name),
            given_value, element, false);
        if (!value.has_value()) {
            return std::unexpected(SubjectEditRefusal{element, property_name, value.error()});
        }
        properties.emplace(property_name, std::move(*value));
    }
    return properties;
}

// How `body` is to be attached: {"free": true}, or a joint with its kind, name
// and properties, read as add_element reads an element's; or the refusal of
// what cannot be read, the joint being the subject of one about it.
std::expected<RigidBodyAttachmentChoice, SubjectEditRefusal> DecodeAttachmentChoice(
    const ElementReference& body, const Json& attachment) {
    if (attachment.contains("free")) {
        if (attachment.at("free") != true) {
            return std::unexpected(SubjectEditRefusal{
                body, std::nullopt, "a body attached free in the world states \"free\": true"});
        }
        return FreeInWorldAttachment{};
    }
    const Json& joint = attachment.at("joint");
    const auto joint_name = joint.at("name").get<std::string>();
    const auto scope = body.name.substr(0, body.name.rfind('/') + 1);
    const ElementReference joint_element{ElementKindNamed(joint.at("kind").get<std::string>()),
                                         scope + joint_name};
    std::expected<PropertyValuesByName, SubjectEditRefusal> properties =
        DecodeGivenProperties(joint_element, joint.at("properties"));
    if (!properties.has_value()) {
        return std::unexpected(properties.error());
    }
    return JointAttachment{.kind = joint_element.kind,
                           .name = joint_name,
                           .properties = *std::move(properties)};
}

Json AddElement(const Json& id, const Json& request, VehicleProjectEditingSession& session) {
    const auto owner = request.value("owner", std::string{});
    const auto name = request.at("name").get<std::string>();
    const ElementReference element{ElementKindNamed(request.at("kind").get<std::string>()),
                                   SubsystemObjectAddress(owner, name)};
    const std::expected<PropertyValuesByName, SubjectEditRefusal> properties =
        DecodeGivenProperties(element, request.at("properties"));
    if (!properties.has_value()) {
        return RefusedEdit(id, properties.error());
    }
    if (element.kind != ElementKind::kRigidBody) {
        if (request.contains("attachment")) {
            return Refused(id, element, std::nullopt,
                           "only a rigid body is created with an attachment");
        }
        const auto created = session.AddElement(element.kind, name, *properties, owner);
        if (!created.has_value()) {
            return RefusedEdit(id, created.error());
        }
        return Accepted(id, session, Json{{"element", EncodeElement(*created)}});
    }
    if (!request.contains("attachment")) {
        return Refused(id, element, std::nullopt,
                       "a rigid body is created with its attachment");
    }
    const std::expected<RigidBodyAttachmentChoice, SubjectEditRefusal> attachment =
        DecodeAttachmentChoice(element, request.at("attachment"));
    if (!attachment.has_value()) {
        return RefusedEdit(id, attachment.error());
    }
    const auto created = session.AddRigidBody(name, *properties, *attachment, owner);
    if (!created.has_value()) {
        return RefusedEdit(id, created.error());
    }
    return Accepted(id, session, Json{{"element", EncodeElement(*created)}});
}

Json SetAttachment(const Json& id, const Json& request, VehicleProjectEditingSession& session) {
    const ElementReference body = DecodeElement(request.at("body"));
    if (body.kind != ElementKind::kRigidBody) {
        return Refused(id, body, std::nullopt, "only a rigid body is attached");
    }
    const std::expected<RigidBodyAttachmentChoice, SubjectEditRefusal> attachment =
        DecodeAttachmentChoice(body, request.at("attachment"));
    if (!attachment.has_value()) {
        return RefusedEdit(id, attachment.error());
    }
    std::optional<Title> note;
    const auto changed = session.SetRigidBodyAttachment(body.name, *attachment, &note);
    if (!changed.has_value()) {
        return RefusedEdit(id, changed.error());
    }
    Json result{{"joint", changed->has_value() ? EncodeElement(**changed) : Json(nullptr)}};
    if (note)
        result["note"] = EncodeTitle(*note);
    return Accepted(id, session, std::move(result));
}

Json RemoveElement(const Json& id, const Json& request, VehicleProjectEditingSession& session) {
    const auto subject = DecodeSubject(request.contains("subject") ? request.at("subject") : request);
    const auto removed = session.RemoveSubject(subject);
    if (!removed.has_value()) {
        return RefusedEdit(id, removed.error());
    }
    return Accepted(id, session, Json{{"removed_elements", EncodeElements(*removed)}});
}

Json GetRemovalConsequences(const Json& id, const Json& request,
                            const VehicleProjectEditingSession& session) {
    const auto subject = DecodeSubject(request.contains("subject") ? request.at("subject") : request);
    const auto consequences = session.CollectRemovalConsequences(subject);
    if (!consequences.has_value()) {
        return RefusedEdit(id, consequences.error());
    }
    Json result{{"removed_elements", EncodeElements(consequences->removed_elements)}};
    if (consequences->note) {
        result["note"] = EncodeTitle(*consequences->note);
    }
    return Accepted(id, session, std::move(result));
}

orvd::configuration::TrackIrregularityData ImportManifest(const Json& request) {
    const auto& series =
        request.at(orvd::vehicle_project_editing::kSeriesUploads).get_ref<const Json::array_t&>();
    std::map<std::string, const Json*> uploads;
    for (const auto& file : series)
        uploads[file.at("name").get<std::string>()] = &file.at("text");
    return orvd::configuration::DecodeTrackIrregularityData(
        request.at(orvd::vehicle_project_editing::kManifestUpload).at("text").get<std::string>(),
        [&](const std::string& identifier) {
            const auto file = uploads.find(identifier + ".json");
            if (file == uploads.end())
                throw std::invalid_argument("missing series file: " + identifier + ".json");
            return file->second->get<std::string>();
        });
}

orvd::configuration::TrackIrregularityData ImportColumns(const Json& request) {
    namespace config = orvd::configuration;
    std::array<std::optional<config::DelimitedSeriesMapping>, config::kIrregularityChannels.size()>
        mapping;
    for (std::size_t i = 0; i < mapping.size(); ++i) {
        const auto& channel = config::kIrregularityChannels[i];
        const orvd::vehicle_project_editing::IrregularityColumnFields names{
            std::string(channel.name)};
        const auto file = request.find(names.file);
        const auto station = request.value(names.station, std::string{});
        const auto value = request.value(names.value, std::string{});
        if (file == request.end() && station.empty() && value.empty())
            continue;
        if (file == request.end() || station.empty() || value.empty())
            throw std::invalid_argument(
                std::string(channel.name) +
                " mapping requires a file, a station column and a value column");
        mapping[i] =
            config::DelimitedSeriesMapping{file->at("name").get<std::string>(),
                                           file->at("text").get<std::string>(), station, value};
    }
    return config::ImportDelimitedTrackIrregularity(
        request.at(orvd::vehicle_project_editing::kDatasetIdentifier).get<std::string>(), mapping);
}

// The response to one request line. Whatever a command throws becomes a
// refusal, so every line is answered.
Json Respond(const std::string& line, std::optional<VehicleProjectEditingSession>& draft,
             const AssetCatalogue& assets) {
    Json id = nullptr;
    try {
        const Json request = Json::parse(line);
        if (request.is_object() && request.contains("id")) {
            id = request.at("id");
        }
        const std::string command = request.at("command").get<std::string>();
        auto* session = draft ? &*draft : nullptr;
        if (command == "get_session") {
            return GetSession(id, session);
        }
        if (command == "list_definitions")
            return AcceptedWhetherOrNotOpen(id, session, ListDefinitions(request));
        if (command == "list_vehicle_projects") {
            return ListVehicleProjects(id, request, session);
        }
        if (command == "open_vehicle") {
            draft.emplace(OpenVehicle(request, assets.data_root));
            return Accepted(id, *draft, Json::object());
        }
        if (command == "open_vehicle_project") {
            draft.emplace(OpenVehicleProject(request, assets));
            return Accepted(id, *draft, SourceFile(*draft));
        }
        if (command == "new_project_from_example") {
            draft.emplace(VehicleProjectEditingSession::NewFromExample(
                request.at("file").get<std::string>(), assets.examples_root,
                assets.data_root, request.at("run_template_path").get<std::string>(),
                orvd::configuration::ReadSimulationSettings(
                    request.at("simulation_settings_path").get<std::string>())));
            return Accepted(id, *draft, Json::object());
        }
        if (command == "new_project_from_template") {
            draft.emplace(NewProjectFromTemplate(request, assets.data_root));
            return Accepted(id, *draft, Json::object());
        }
        if (!session) {
            throw std::invalid_argument(
                "nothing is open; send open_vehicle, open_vehicle_project or "
                "start a new project first");
        }
        VehicleProjectEditingSession& open_session = *session;
        if (command == "get_model_tree")
            return Accepted(id, open_session, EncodeModelTree(open_session.project(), assets, open_session.model_only()));
        if (command == "get_outline")
            return Accepted(id, open_session, EncodeOutline(open_session.project()));
        if (command == "get_properties")
            return GetProperties(id, request, open_session);
        if (command == "describe_element_kinds") {
            const auto owner = request.value("owner", std::string{});
            const auto& project = open_session.project();
            auto frame = project.reference_frame();
            if (!owner.empty()) {
                const auto& state = orvd::vehicle_project::SubsystemInstanceAt(project.subsystems, owner).model.initial_state;
                frame = state ? state->reference_frame : orvd::vehicle_project::InitialStateReferenceFrame::kWorld;
            }
            return Accepted(id, open_session,
                            DescribeElementKinds(frame, open_session.model_only(), project, owner));
        }
        if (command == "replace_tyre_parameters") {
            const auto changed = open_session.ReplaceTyreParameters(
                request.at("element_name").get<std::string>(),
                orvd::configuration::LoadFe253ParametersFromJsonFile(request.at("parameters_path").get<std::string>()));
            if (!changed) return RefusedEdit(id, changed.error());
            return Accepted(id, open_session, Json::object());
        }
        if (command == "solve_preload") {
            const auto largest = open_session.SolvePreload();
            return Accepted(id, open_session, {{"report", PreloadReport(largest)}});
        }
        if (command == "solve_running_start") {
            open_session.SolveRunningStart(request.at("speed_meters_per_second").get<double>());
            return Accepted(id, open_session, Json::object());
        }
        if (command == "close_start_on_constraints") {
            const orvd::configuration::HeldAtStart held{
                request.at("held_free_bodies").get<std::vector<std::string>>(),
                request.at("held_joints").get<std::vector<std::string>>()};
            const auto changes = request.at("preview").get<bool>()
                                     ? open_session.PreviewClosingStartOnConstraints(held)
                                     : open_session.CloseStartOnConstraints(held);
            return Accepted(id, open_session, {{"report", StartChangeReport(changes)}});
        }
        if (command == "replace_track_geometry") {
            open_session.ReplaceTrackGeometry(
                orvd::configuration::LoadTrackGeometryRecordFromJsonFile(
                    request.at("track_geometry_path").get<std::string>()));
            return Accepted(id, open_session, Json::object());
        }
        if (command == "replace_track_cross_section") {
            open_session.ReplaceTrackCrossSection(
                orvd::configuration::LoadTrackCrossSectionFromJsonFile(
                    request.at("track_cross_section_path").get<std::string>()));
            return Accepted(id, open_session, Json::object());
        }
        if (command == "select_track_irregularity") {
            const auto source = request.at("library_identifier").get<std::string>();
            open_session.SelectLibraryIrregularity(
                source == orvd::vehicle_project_editing::kNoIrregularityChoice
                    ? std::nullopt
                    : std::optional(source));
            return Accepted(id, open_session, Json::object());
        }
        if (command == "generate_track_irregularity") {
            open_session.SelectIrregularitySpectrum(
                orvd::vehicle_project::SpectrumFromWord(request.at("spectrum").get<std::string>()));
            return Accepted(id, open_session, Json::object());
        }
        if (command == "import_irregularity_manifest" || command == "import_irregularity_columns") {
            open_session.ImportIrregularity(command == "import_irregularity_manifest"
                                                ? ImportManifest(request)
                                                : ImportColumns(request));
            return Accepted(id, open_session, Json::object());
        }
        if (command == "edit_sequence") {
            const auto row = DecodeSequence(request.at("sequence"));
            try {
                const auto index = NonnegativeInteger(request.at("index"));
                const auto edit = DecodeSequenceEdit(request);
                const auto selected = open_session.EditSequence(row, index, edit);
                if (!selected)
                    return RefusedEdit(id, selected.error());
                return Accepted(id, open_session, {{"subject", EncodeSubject(*selected)}});
            } catch (const std::invalid_argument& malformed_request) {
                return Refused(id, row, std::nullopt, malformed_request.what());
            }
        }
        if (command == "preview_time_value")
            return PreviewTimeValue(id, request, open_session);
        if (command == "get_plot")
            return GetPlot(id, request, open_session);
        if (command == "set_property") {
            return SetProperty(id, request, open_session);
        }
        if (command == "add_instance") {
            const auto& ref = request.at("definition");
            const bool library = ref.contains("data_file");
            const auto added = open_session.AddSubsystem(request.at("name").get<std::string>(),
                {library, ref.at(library ? "data_file" : "file").get<std::string>()},
                request.value("owner", std::string{}), assets.examples_root);
            if (!added)
                return RefusedEdit(id, added.error());
            Json result{{"subject", EncodeSubject(added->subject)}};
            if (added->adopted_contact_settings)
                result["note"] = {{"en", "Shared wheel–rail settings were copied from this instance. You can edit them in the root project."},
                                  {"zh", "工程已采用此实例的共用轮轨设置，可在根工程中修改。"}};
            return Accepted(id, open_session, std::move(result));
        }
        if (command == "add_element") {
            return AddElement(id, request, open_session);
        }
        if (command == "set_attachment") {
            return SetAttachment(id, request, open_session);
        }
        if (command == "remove_element") {
            return RemoveElement(id, request, open_session);
        }
        if (command == "get_removal_consequences") {
            return GetRemovalConsequences(id, request, open_session);
        }
        if (command == "undo" || command == "redo") {
            std::optional<PropertySubject> selected;
            if (request.contains("subject") && !request.at("subject").is_null())
                selected = DecodeSubject(request.at("subject"));
            const auto restored = command == "undo" ? open_session.Undo(selected)
                                                    : open_session.Redo(selected);
            Json result = Json::object();
            if (restored != selected)
                result["subject"] = restored ? EncodeSubject(*restored) : Json(nullptr);
            return Accepted(id, open_session, std::move(result));
        }
        if (command == "save_vehicle_project") {
            open_session.SaveVehicleProject();
            return Accepted(id, open_session, Json::object());
        }
        if (command == "save_vehicle_project_as") {
            open_session.SaveVehicleProjectAs(DecodeVehicleProjectFileLocation(request));
            return Accepted(id, open_session, Json::object());
        }
        if (command == "freeze_project") {
            const auto file = open_session.FreezeProject(request.at("directory").get<std::string>());
            if (!file) {
                const auto& refusal = file.error();
                return Refused(id, refusal.subject, refusal.property_name, refusal.reason);
            }
            const auto original = open_session.DocumentPath();
            const auto& source = open_session.associated_file();
            const Json directory = source ? Json(std::filesystem::absolute(source->directory).string())
                                          : Json(nullptr);
            return Accepted(id, open_session, Json{
                {"name", file->name}, {"file", orvd::vehicle_project::VehicleProjectFilePath(*file).string()},
                {"source_directory", directory},
                {"source_file", original.empty() ? Json(nullptr) : Json(std::filesystem::absolute(original).string())}});
        }
        if (command == "get_visual_geometry") {
            return Accepted(id, open_session, EncodeVisualGeometry(open_session.project()));
        }
        if (command == "check") {
            return Accepted(id, open_session, EncodeCheckReport(open_session.CheckMechanics()));
        }
        if (command == "get_preview") {
            return Accepted(id, open_session,
                            Json{{"preview", EncodePreview(open_session.preview())}});
        }
        throw std::invalid_argument("'" + command + "' is not a command");
    } catch (const std::exception& refusal) {
        return Refused(id, std::nullopt, std::nullopt, refusal.what());
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        AssetCatalogue assets;
        for (int i = 1; i < argc; i += 2) {
            const std::string_view option(argv[i]);
            if (i + 1 == argc || (option != "--data-root" && option != "--examples-root")) {
                std::fprintf(stderr, "usage: %s [--data-root DIRECTORY] [--examples-root DIRECTORY]\n", argv[0]);
                return 2;
            }
            auto& root = option == "--data-root" ? assets.data_root : assets.examples_root;
            root = std::filesystem::absolute(argv[i + 1]);
        }
        if (!assets.data_root.empty()) {
            const auto irregularities = orvd::configuration::TrackIrregularityLibrary(assets.data_root);
            const auto library = irregularities.parent_path();
            assets.geometries = ListJsonAssets(library / "geometries");
            assets.tyre_properties = ListTyreProperties(assets.data_root / "vehicle_library");
            assets.cross_sections = ListJsonAssets(library / "cross_sections");
            assets.irregularities = ListJsonAssets(irregularities);
            for (auto& option : assets.irregularities)
                option.value = option.label;
        }
        std::optional<VehicleProjectEditingSession> draft;
        std::string line;
        while (std::getline(std::cin, line)) {
            std::cout << Respond(line, draft, assets).dump() << '\n' << std::flush;
        }
        return 0;
    } catch (const std::filesystem::filesystem_error& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
