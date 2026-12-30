package pkg_gantrycrane "Gantry crane models, 3D views and anti-sway control testbenches"
  extends Modelica.Icons.Package;

  package Models "Physical models"
    extends Modelica.Icons.Package;

    model mdl_rope "Elastic rope: pulls when stretched, goes slack (zero force) when short"
      extends Modelica.Mechanics.Translational.Interfaces.PartialCompliant;
      parameter Modelica.Units.SI.Length L_unstretched(min = 0) "Unstretched length";
      parameter Modelica.Units.SI.TranslationalSpringConstant c_rope "Axial stiffness";
      parameter Modelica.Units.SI.TranslationalDampingConstant d_rope "Axial damping";
      Modelica.Units.SI.Velocity v_rel "Elongation speed";
    equation
      v_rel = der(s_rel);
      f = if s_rel > L_unstretched then max(0, c_rope*(s_rel - L_unstretched) + d_rope*v_rel) else 0;
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Line(points = {{-90, 0}, {-60, 0}, {-45, 20}, {-15, -20}, {15, 20}, {45, -20}, {60, 0}, {90, 0}}, color = {0, 0, 0}, thickness = 0.5), Text(extent = {{-100, -30}, {100, -60}}, textString = "rope", textColor = {0, 0, 0}), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end mdl_rope;

    model mdl_ropenode "Point mass joining two rope segments (translation only)"
      outer Modelica.Mechanics.MultiBody.World world;
      parameter Modelica.Units.SI.Mass m(min = Modelica.Constants.small) "Mass";
      Modelica.Mechanics.MultiBody.Interfaces.Frame_a frame_a annotation(
        Placement(transformation(extent = {{-16, -16}, {16, 16}})));
      Modelica.Units.SI.Position r_0[3](each stateSelect = StateSelect.prefer) "Position, world frame";
      Modelica.Units.SI.Velocity v_0[3](each stateSelect = StateSelect.prefer) "Velocity, world frame";
    equation
      // Line forces do not define an orientation, so the node provides it
      Connections.root(frame_a.R);
      frame_a.R = Modelica.Mechanics.MultiBody.Frames.nullRotation();
      r_0 = frame_a.r_0;
      v_0 = der(r_0);
      m*der(v_0) = frame_a.f + m*world.gravityAcceleration(r_0);
      // No torque equation: the line forces on both sides already set it to zero
      annotation(
        Icon(graphics = {Ellipse(extent = {{-50, 50}, {50, -50}}, fillPattern = FillPattern.Solid), Text(extent = {{-150, 100}, {150, 60}}, textString = "%name", textColor = {0, 0, 255})}));
    end mdl_ropenode;

    model mdl_ropechain "Rope as n damped-spring segments in series, joined by point masses"
      outer Modelica.Mechanics.MultiBody.World world;
      parameter Integer n(min = 1) = 1 "Number of rope segments" annotation(Evaluate = true);
      parameter Modelica.Units.SI.Length L_unstretched(min = 0) "Unstretched length of the whole rope";
      parameter Modelica.Units.SI.TranslationalSpringConstant c_rope "Axial stiffness of the whole rope";
      parameter Modelica.Units.SI.TranslationalDampingConstant d_rope "Axial damping of the whole rope";
      parameter Modelica.Units.SI.Mass m_rope(min = Modelica.Constants.small) = 2 "Rope mass, used only if n > 1";
      parameter Modelica.Units.SI.Position r_a_start[3] "Initial world position of the upper end";
      parameter Modelica.Units.SI.Position r_b_start[3] "Initial world position of the lower end";
      Modelica.Mechanics.MultiBody.Interfaces.Frame_a frame_a "Upper end" annotation(
        Placement(transformation(extent = {{-116, -16}, {-84, 16}})));
      Modelica.Mechanics.MultiBody.Interfaces.Frame_b frame_b "Lower end" annotation(
        Placement(transformation(extent = {{84, -16}, {116, 16}})));
      Modelica.Mechanics.MultiBody.Forces.LineForceWithMass line[n](each m = 0, each animateLine = false, each animateMass = false);
      Models.mdl_rope segment[n](each L_unstretched = L_unstretched/n, each c_rope = n*c_rope, each d_rope = n*d_rope);
      Models.mdl_ropenode node[n - 1](
        each m = m_rope/n,
        r_0(start = {r_a_start + i/n*(r_b_start - r_a_start) for i in 1:n - 1}, each fixed = true),
        v_0(each start = 0, each fixed = true));
    protected
      Modelica.Units.SI.Position p[n + 1, 3] "Segment end points, world frame";
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape view_segment[n](
        each shapeType = "cylinder",
        each color = {40, 40, 45},
        r = p[1:n, :],
        lengthDirection = {(p[i + 1, :] - p[i, :])/segment[i].s_rel for i in 1:n},
        each widthDirection = {0, 0, 1},
        length = segment.s_rel,
        each width = 0.05,
        each height = 0.05) if world.enableAnimation;
    equation
      p[1, :] = frame_a.r_0;
      p[n + 1, :] = frame_b.r_0;
      for i in 1:n - 1 loop
        p[i + 1, :] = node[i].frame_a.r_0;
      end for;
      connect(frame_a, line[1].frame_a);
      connect(line[n].frame_b, frame_b);
      for i in 1:n - 1 loop
        connect(line[i].frame_b, node[i].frame_a);
        connect(node[i].frame_a, line[i + 1].frame_a);
      end for;
      for i in 1:n loop
        connect(line[i].flange_a, segment[i].flange_a);
        connect(segment[i].flange_b, line[i].flange_b);
      end for;
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Line(points = {{-100, 0}, {-80, 0}, {-70, 20}, {-55, -20}, {-45, 0}, {-15, 0}, {-5, 20}, {10, -20}, {20, 0}, {100, 0}}, thickness = 0.5), Ellipse(extent = {{-38, 8}, {-22, -8}}, fillPattern = FillPattern.Solid), Ellipse(extent = {{42, 8}, {58, -8}}, fillPattern = FillPattern.Solid), Text(extent = {{-100, -30}, {100, -60}}, textString = "n = %n"), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end mdl_ropechain;

    model mdl_pin "Mechanical pin (axis = z of frame_a) with small elastic compliance"
      extends Modelica.Mechanics.MultiBody.Interfaces.PartialTwoFrames;
      parameter Real c_pin(unit = "N/m") = 1e7 "Translational stiffness";
      parameter Real d_pin(unit = "N.s/m") = 2e5 "Translational damping";
      parameter Real c_tilt(unit = "N.m/rad") = 5e6 "Stiffness against tilting about x and y";
      parameter Real d_tilt(unit = "N.m.s/rad") = 2e5 "Damping against tilting about x and y";
      parameter Real d_axis(unit = "N.m.s/rad") = 100 "Friction about the pin axis z";
      Modelica.Units.SI.Position r_rel[3] "frame_b relative to frame_a, resolved in frame_a";
      Modelica.Units.SI.Force f_pin[3] "Pin reaction force, resolved in frame_a";
    protected
      Modelica.Mechanics.MultiBody.Frames.Orientation R_rel;
      Real phi[3] "Small relative rotation angles";
    equation
      R_rel = Modelica.Mechanics.MultiBody.Frames.relativeRotation(frame_a.R, frame_b.R);
      phi = {R_rel.T[2, 3], R_rel.T[3, 1], R_rel.T[1, 2]};
      r_rel = Modelica.Mechanics.MultiBody.Frames.resolve2(frame_a.R, frame_b.r_0 - frame_a.r_0);
      f_pin = c_pin*r_rel + d_pin*der(r_rel);
      frame_b.f = Modelica.Mechanics.MultiBody.Frames.resolve2(R_rel, f_pin);
      frame_b.t = {c_tilt*phi[1] + d_tilt*R_rel.w[1], c_tilt*phi[2] + d_tilt*R_rel.w[2], d_axis*R_rel.w[3]};
      frame_a.f = -f_pin;
      frame_a.t = -Modelica.Mechanics.MultiBody.Frames.resolve1(R_rel, frame_b.t) - cross(r_rel, f_pin);
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-100, 8}, {-30, -8}}, fillColor = {175, 180, 188}, lineColor = {0, 0, 0}, fillPattern = FillPattern.Solid), Rectangle(extent = {{30, 8}, {100, -8}}, fillColor = {175, 180, 188}, lineColor = {0, 0, 0}, fillPattern = FillPattern.Solid), Ellipse(extent = {{-34, 34}, {34, -34}}, fillColor = {175, 180, 188}, fillPattern = FillPattern.Solid), Ellipse(extent = {{-12, 12}, {12, -12}}, fillColor = {45, 45, 52}, fillPattern = FillPattern.Solid), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}),
        Documentation(info = "<html><p>Connect <code>frame_a</code> to the base (ground or a moving bogie) and <code>frame_b</code> to the structure. The compliance lets two pins be used on one rigid structure without over-constraining the model.</p></html>"));
    end mdl_pin;

    model mdl_gantrycrane "Gantry crane on two pins, with driven trolley and elastic rope"
      outer Modelica.Mechanics.MultiBody.World world;
      parameter Modelica.Units.SI.Position r_mount[3] = {0, 0, 0} "Initial world position of the point midway between the pins";
      final parameter Modelica.Units.SI.Length L_span = 8.0 "Distance between the pins";
      final parameter Modelica.Units.SI.Length H_beam = 6.0 "Beam centreline above the pins";
      final parameter Modelica.Units.SI.Length H_anchor = H_beam - 0.3 "Rope exit height";
      parameter Modelica.Units.SI.Mass m_structure = 3000 "Beam, legs and foundations";
      parameter Modelica.Units.SI.Mass m_trolley = 200 "Trolley";
      parameter Modelica.Units.SI.Length L_rope = 3.5 "Unstretched rope length";
      parameter Modelica.Units.SI.TranslationalSpringConstant c_rope = 5e4 "Rope stiffness";
      parameter Modelica.Units.SI.TranslationalDampingConstant d_rope = 1500 "Rope damping";
      parameter Integer n_rope(min = 1) = 1 "Number of rope segments" annotation(Evaluate = true);
      parameter Modelica.Units.SI.Mass m_rope = 2 "Rope mass, used only if n_rope > 1";
      parameter Modelica.Units.SI.Length s_rope_start = L_rope "Initial stretched rope length";
      parameter Modelica.Units.SI.Position x_trolley_start = -2 "Trolley start, measured from mid-span";
      Modelica.Mechanics.MultiBody.Interfaces.Frame_a frame_pin_left "Base side of the left foundation pin" annotation(
        Placement(transformation(origin = {-60, -100}, extent = {{-16, -16}, {16, 16}}, rotation = 90), iconTransformation(origin = {-67, -103}, extent = {{-21, -21}, {21, 21}}, rotation = 90)));
      Modelica.Mechanics.MultiBody.Interfaces.Frame_a frame_pin_right "Base side of the right foundation pin" annotation(
        Placement(transformation(origin = {60, -100}, extent = {{-16, -16}, {16, 16}}, rotation = 90), iconTransformation(origin = {67, -103}, extent = {{-21, -21}, {21, 21}}, rotation = 90)));
      Modelica.Mechanics.Translational.Interfaces.Flange_a flange_trolley "Trolley drive" annotation(
        Placement(transformation(origin = {-58, 54}, extent = {{-10, -10}, {10, 10}}), iconTransformation(origin = {-110, 70}, extent = {{-10, -10}, {10, 10}})));
      Modelica.Mechanics.Translational.Interfaces.Flange_b flange_support "Drive reaction (on the beam)" annotation(
        Placement(transformation(origin = {-100, 30}, extent = {{-10, -10}, {10, 10}}), iconTransformation(origin = {-110, 30}, extent = {{-10, -10}, {10, 10}})));
      Modelica.Mechanics.MultiBody.Interfaces.Frame_b frame_load "Lower rope end" annotation(
        Placement(transformation(origin = {100, -60}, extent = {{-16, -16}, {16, 16}}), iconTransformation(origin = {0, -26}, extent = {{-20, -20}, {20, 20}}, rotation = -90)));
      Modelica.Blocks.Interfaces.RealOutput s_trolley(unit = "m") "Trolley position from mid-span" annotation(
        Placement(transformation(origin = {110, 80}, extent = {{-10, -10}, {10, 10}}), iconTransformation(origin = {110, 70}, extent = {{-10, -10}, {10, 10}})));
      Modelica.Blocks.Interfaces.RealOutput phi_swing(unit = "rad") "Rope angle from vertical" annotation(
        Placement(transformation(origin = {110, 20}, extent = {{-10, -10}, {10, 10}}), iconTransformation(origin = {110, 20}, extent = {{-10, -10}, {10, 10}})));
      Modelica.Blocks.Interfaces.RealOutput x_load(unit = "m") "Hook position from mid-span" annotation(
        Placement(transformation(origin = {110, -10}, extent = {{-10, -10}, {10, 10}}), iconTransformation(origin = {110, -20}, extent = {{-10, -10}, {10, 10}})));
      Models.mdl_pin pin_left annotation(
        Placement(transformation(origin = {-60, -70}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));
      Models.mdl_pin pin_right annotation(
        Placement(transformation(origin = {60, -70}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));
      Modelica.Mechanics.MultiBody.Parts.FixedTranslation leg_left(r = {-L_span/2, 0, 0}, animation = false) annotation(
        Placement(transformation(origin = {-30, -40}, extent = {{-10, -10}, {10, 10}}, rotation = 180)));
      Modelica.Mechanics.MultiBody.Parts.FixedTranslation leg_right(r = {L_span/2, 0, 0}, animation = false) annotation(
        Placement(transformation(origin = {30, -40}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
      Modelica.Mechanics.MultiBody.Parts.Body body_structure(m = m_structure, r_CM = {0, 0.8*H_beam, 0}, animation = false, useQuaternions = false, I_11 = m_structure*4, I_22 = m_structure*L_span^2/8, I_33 = m_structure*L_span^2/8, r_0(start = r_mount - {0, (m_structure + m_trolley)*world.g/2e7, 0}, each fixed = true), v_0(start = {0, 0, 0}, each fixed = true), angles_fixed = true, w_0_fixed = true) annotation(
        Placement(transformation(origin = {0, -10}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));
      Modelica.Mechanics.MultiBody.Parts.FixedTranslation mast(r = {0, H_beam, 0}, animation = false) annotation(
        Placement(transformation(origin = {-60, 20}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
      Modelica.Mechanics.MultiBody.Joints.Prismatic joint_trolley(useAxisFlange = true, n = {1, 0, 0}, s(start = x_trolley_start, fixed = true), v(start = 0, fixed = true)) annotation(
        Placement(transformation(origin = {-30, 20}, extent = {{-10, -10}, {10, 10}})));
      Modelica.Mechanics.MultiBody.Parts.Body body_trolley(m = m_trolley, r_CM = {0, 0.45, 0}, animation = false) annotation(
        Placement(transformation(origin = {20, 50}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
      Modelica.Mechanics.MultiBody.Parts.FixedTranslation anchor(r = {0, H_anchor - H_beam, 0}, animation = false) annotation(
        Placement(transformation(origin = {10, 20}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
      Models.mdl_ropechain rope(n = n_rope, L_unstretched = L_rope, c_rope = c_rope, d_rope = d_rope, m_rope = m_rope,
        r_a_start = r_mount + {x_trolley_start, H_anchor, 0},
        r_b_start = r_mount + {x_trolley_start, H_anchor - s_rope_start, 0}) annotation(
        Placement(transformation(origin = {50, 20}, extent = {{-10, -10}, {10, 10}})));
      Additional.view_structure view_beam annotation(
        Placement(transformation(origin = {30, -10}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
      Additional.view_trolley view_cart annotation(
        Placement(transformation(origin = {-10, 60}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
      Modelica.Units.SI.Position r_cable[3] "Rope vector, world frame";
      Modelica.Units.SI.Length s_cable "Stretched rope length";
    equation
      r_cable = frame_load.r_0 - anchor.frame_b.r_0;
      s_cable = sqrt(r_cable*r_cable);
      s_trolley = joint_trolley.s;
      phi_swing = atan2(r_cable[1], -r_cable[2]);
      x_load = frame_load.r_0[1] - body_structure.frame_a.r_0[1];
      connect(frame_pin_left, pin_left.frame_a) annotation(
        Line(points = {{-60, -100}, {-60, -80}}, color = {95, 95, 95}, thickness = 0.5));
      connect(frame_pin_right, pin_right.frame_a) annotation(
        Line(points = {{60, -100}, {60, -80}}, color = {95, 95, 95}, thickness = 0.5));
      connect(pin_left.frame_b, leg_left.frame_b) annotation(
        Line(points = {{-60, -60}, {-60, -40}, {-40, -40}}, color = {95, 95, 95}, thickness = 0.5));
      connect(pin_right.frame_b, leg_right.frame_b) annotation(
        Line(points = {{60, -60}, {60, -40}, {40, -40}}, color = {95, 95, 95}, thickness = 0.5));
      connect(leg_left.frame_a, body_structure.frame_a) annotation(
        Line(points = {{-20, -40}, {0, -40}, {0, -20}}, color = {95, 95, 95}, thickness = 0.5));
      connect(leg_right.frame_a, body_structure.frame_a) annotation(
        Line(points = {{20, -40}, {0, -40}, {0, -20}}, color = {95, 95, 95}, thickness = 0.5));
      connect(body_structure.frame_a, mast.frame_a) annotation(
        Line(points = {{0, -20}, {-80, -20}, {-80, 20}, {-70, 20}}, color = {95, 95, 95}, thickness = 0.5));
      connect(body_structure.frame_a, view_beam.frame_a) annotation(
        Line(points = {{0, -20}, {16, -20}, {16, -10}, {20, -10}}, color = {95, 95, 95}, thickness = 0.5));
      connect(mast.frame_b, joint_trolley.frame_a) annotation(
        Line(points = {{-50, 20}, {-40, 20}}, color = {95, 95, 95}, thickness = 0.5));
      connect(joint_trolley.frame_b, anchor.frame_a) annotation(
        Line(points = {{-20, 20}, {0, 20}}, color = {95, 95, 95}, thickness = 0.5));
      connect(joint_trolley.frame_b, body_trolley.frame_a) annotation(
        Line(points = {{-20, 20}, {-8, 20}, {-8, 50}, {10, 50}}, color = {95, 95, 95}, thickness = 0.5));
      connect(joint_trolley.frame_b, view_cart.frame_a) annotation(
        Line(points = {{-20, 20}, {-20, 60}}, color = {95, 95, 95}, thickness = 0.5));
      connect(anchor.frame_b, rope.frame_a) annotation(
        Line(points = {{20, 20}, {40, 20}}, color = {95, 95, 95}, thickness = 0.5));
      connect(rope.frame_b, frame_load) annotation(
        Line(points = {{60, 20}, {72, 20}, {72, -60}, {100, -60}}, color = {95, 95, 95}, thickness = 0.5));
      connect(flange_trolley, joint_trolley.axis) annotation(
        Line(points = {{-58, 54}, {-58, 36}, {-22, 36}, {-22, 26}}, color = {0, 127, 0}));
      connect(flange_support, joint_trolley.support) annotation(
        Line(points = {{-100, 30}, {-34, 30}, {-34, 26}}, color = {0, 127, 0}));
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Text(origin = {-2, -8}, textColor = {0, 0, 255}, extent = {{-150, 140}, {150, 110}}, textString = "%name"), Rectangle(fillColor = {250, 200, 20}, fillPattern = FillPattern.Solid, extent = {{-90, 76}, {90, 62}}), Line(points = {{-70, 62}, {-82, -78}}, color = {230, 170, 0}, thickness = 1), Line(points = {{-70, 62}, {-52, -78}}, color = {230, 170, 0}, thickness = 1), Line(points = {{70, 62}, {82, -78}}, color = {230, 170, 0}, thickness = 1), Line(points = {{70, 62}, {52, -78}}, color = {230, 170, 0}, thickness = 1), Rectangle(fillColor = {95, 100, 112}, fillPattern = FillPattern.Solid, extent = {{-88, -78}, {-46, -90}}), Rectangle(fillColor = {95, 100, 112}, fillPattern = FillPattern.Solid, extent = {{46, -78}, {88, -90}}), Rectangle(origin = {-14, 10}, fillColor = {140, 45, 45}, fillPattern = FillPattern.Solid, extent = {{-4, 78}, {32, 56}}), Line(origin = {-12, 0}, points = {{12, 66}, {12, -20}}, color = {40, 40, 40}, thickness = 0.5), Line(origin = {40, 67.19}, points = {{-38.7194, -87.1945}, {59.2806, -87.1945}}, pattern = LinePattern.Dot)}),
        Diagram(coordinateSystem(extent = {{-100, -100}, {100, 100}}), graphics),
        Documentation(info = "<html><p>Rigid gantry on two compliant pins. Connect both pins to the ground, or to moving bases. Drive the trolley between <code>flange_trolley</code> and <code>flange_support</code>. Attach the load to <code>frame_load</code>. Axes: x along the beam, y up, z towards the viewer.</p></html>"));
    end mdl_gantrycrane;

    model mdl_container "Container with slings, hung at frame_a (the hook)"
      outer Modelica.Mechanics.MultiBody.World world;
      parameter Modelica.Units.SI.Mass m = 1000 "Mass";
      parameter Modelica.Units.SI.Position r_start[3] = {0, 2, 0} "Initial hook position, world frame";
      parameter Real d_air(unit = "N.s/m") = 10 "Air drag";
      final parameter Modelica.Units.SI.Length h_cm = 1.05 "Centre of mass below the hook";
      final parameter Modelica.Units.SI.Inertia I_pitch = m*(1.8^2 + 1.1^2)/12 "Inertia about the swing axis";
      Modelica.Mechanics.MultiBody.Interfaces.Frame_a frame_a "Hook" annotation(
        Placement(transformation(origin = {0, 100}, extent = {{-16, -16}, {16, 16}}, rotation = -90), iconTransformation(origin = {0, 106}, extent = {{-20, -20}, {20, 20}}, rotation = -90)));
      Modelica.Mechanics.MultiBody.Parts.Body body(m = m, r_CM = {0, -h_cm, 0}, animation = false, I_11 = m*(1.1^2 + 1.1^2)/12, I_22 = m*(1.8^2 + 1.1^2)/12, I_33 = I_pitch, useQuaternions = false, r_0(start = r_start, each fixed = true), v_0(start = {0, 0, 0}, each fixed = true), angles_fixed = true, w_0_fixed = true) annotation(
        Placement(transformation(origin = {0, 20}, extent = {{-10, -10}, {10, 10}}, rotation = -90)));
      Modelica.Mechanics.MultiBody.Forces.WorldForce drag(animation = false) annotation(
        Placement(transformation(origin = {0, -30}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));
      Modelica.Blocks.Sources.RealExpression f_drag[3](y = -d_air*der(frame_a.r_0)) annotation(
        Placement(transformation(origin = {0, -70}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));
      Additional.view_containershape view_box annotation(
        Placement(transformation(origin = {40, 50}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
    equation
      connect(frame_a, body.frame_a) annotation(
        Line(points = {{0, 100}, {0, 30}}, color = {95, 95, 95}, thickness = 0.5));
      connect(frame_a, view_box.frame_a) annotation(
        Line(points = {{0, 100}, {0, 50}, {30, 50}}, color = {95, 95, 95}, thickness = 0.5));
      connect(frame_a, drag.frame_b) annotation(
        Line(points = {{0, 100}, {0, 50}, {-30, 50}, {-30, -10}, {0, -10}, {0, -20}}, color = {95, 95, 95}, thickness = 0.5));
      connect(f_drag.y, drag.force) annotation(
        Line(points = {{0, -59}, {0, -42}}, color = {0, 0, 127}, thickness = 0.25));
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Line(points = {{0, 100}, {-60, 20}}, thickness = 0.5), Line(points = {{0, 100}, {60, 20}}, thickness = 0.5), Rectangle(fillColor = {55, 135, 215}, fillPattern = FillPattern.Solid, extent = {{-70, 20}, {70, -70}}), Line(points = {{-45, 10}, {-45, -60}}, color = {30, 90, 160}, thickness = 1), Line(points = {{-15, 10}, {-15, -60}}, color = {30, 90, 160}, thickness = 1), Line(points = {{15, 10}, {15, -60}}, color = {30, 90, 160}, thickness = 1), Line(points = {{45, 10}, {45, -60}}, color = {30, 90, 160}, thickness = 1), Text(origin = {0, -212}, textColor = {0, 0, 255}, extent = {{-150, 140}, {150, 110}}, textString = "%name")}));
    end mdl_container;

    model mdl_teststation "Crane, load, drive and requirement monitor on fixed foundations"
      parameter Modelica.Units.SI.Position x_station = 0 "World x position of the station";
      parameter Modelica.Units.SI.Position x_start = -2 "Start position from mid-span";
      parameter Modelica.Units.SI.Position x_target = 2 "Target position from mid-span";
      parameter Modelica.Units.SI.Mass m_load = 500 "Container mass";
      parameter Integer n_rope(min = 1) = 10 "Number of rope segments" annotation(Evaluate = true);
      Modelica.Blocks.Interfaces.RealInput F_drive(unit = "N") "Trolley drive force" annotation(
        Placement(transformation(origin = {-140, 76}, extent = {{-20, -20}, {20, 20}}), iconTransformation(origin = {-110, 0}, extent = {{-10, -10}, {10, 10}})));
      Modelica.Blocks.Interfaces.RealOutput s_trolley(unit = "m") annotation(
        Placement(transformation(origin = {102, 76}, extent = {{-10, -10}, {10, 10}}), iconTransformation(origin = {110, 0}, extent = {{-10, -10}, {10, 10}})));
      Models.mdl_gantrycrane crane(r_mount = {x_station, 0, 0}, x_trolley_start = x_start, n_rope = n_rope, s_rope_start = crane.L_rope + m_load*Modelica.Constants.g_n/crane.c_rope) annotation(
        Placement(transformation(origin = {10, 34}, extent = {{-60, -60}, {60, 60}})));
      Models.mdl_container container(m = m_load, r_start = {x_station + x_start, crane.H_anchor - crane.L_rope - m_load*Modelica.Constants.g_n/crane.c_rope, 0}) annotation(
        Placement(transformation(origin = {10, -28}, extent = {{-16, -16}, {16, 16}})));
      Modelica.Mechanics.MultiBody.Parts.Fixed base_left(r = {x_station - crane.L_span/2, 0, 0}, animation = false) annotation(
        Placement(transformation(origin = {-30, -62}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));
      Modelica.Mechanics.MultiBody.Parts.Fixed base_right(r = {x_station + crane.L_span/2, 0, 0}, animation = false) annotation(
        Placement(transformation(origin = {50, -60}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));
      Modelica.Mechanics.Translational.Sources.Force drive(useSupport = true) annotation(
        Placement(transformation(origin = {-82, 76}, extent = {{-14, -14}, {14, 14}})));
      Additional.view_target target(r_target = {x_station + x_target, 0, 0}, color = {40, 200, 100}) annotation(
        Placement(transformation(origin = {10, -90}, extent = {{-12, -12}, {12, 12}})));
      Additional.view_loadshadow shadow(x = x_station + crane.x_load) annotation(
        Placement(transformation(origin = {10, -64}, extent = {{-10, -10}, {10, 10}})));
    equation
      connect(F_drive, drive.f) annotation(
        Line(points = {{-140, 76}, {-99, 76}}, color = {0, 0, 127}));
      connect(drive.flange, crane.flange_trolley) annotation(
        Line(points = {{-68, 76}, {-56, 76}}, color = {0, 127, 0}));
      connect(drive.support, crane.flange_support) annotation(
        Line(points = {{-82, 62}, {-74, 62}, {-74, 52}, {-56, 52}}, color = {0, 127, 0}));
      connect(crane.frame_load, container.frame_a) annotation(
        Line(points = {{10, 18}, {10, -10.6}}, color = {95, 95, 95}));
      connect(crane.frame_pin_right, base_right.frame_b) annotation(
        Line(points = {{50, -28}, {50, -40.8}, {50.2, -40.8}, {50.2, -49.8}}, color = {95, 95, 95}));
      connect(base_left.frame_b, crane.frame_pin_left) annotation(
        Line(points = {{-30, -52}, {-30, -28}}, color = {95, 95, 95}));
      connect(crane.s_trolley, s_trolley) annotation(
        Line(points = {{76, 76}, {102, 76}}, color = {0, 0, 127}));
      annotation(
        Icon(coordinateSystem(extent = {{-180, -120}, {120, 120}}), graphics = {Rectangle(fillColor = {250, 200, 20}, fillPattern = FillPattern.Solid, extent = {{-90, 76}, {90, 62}}), Line(points = {{-70, 62}, {-82, -78}}, color = {230, 170, 0}, thickness = 1), Line(points = {{-70, 62}, {-52, -78}}, color = {230, 170, 0}, thickness = 1), Line(points = {{70, 62}, {82, -78}}, color = {230, 170, 0}, thickness = 1), Line(points = {{70, 62}, {52, -78}}, color = {230, 170, 0}, thickness = 1), Rectangle(fillColor = {95, 100, 112}, fillPattern = FillPattern.Solid, extent = {{-88, -78}, {-46, -90}}), Rectangle(fillColor = {95, 100, 112}, fillPattern = FillPattern.Solid, extent = {{46, -78}, {88, -90}}), Line(origin = {-12, 0}, points = {{13, 66}, {13, -20}}, color = {40, 40, 40}, thickness = 0.5), Rectangle(origin = {-14, 2}, fillColor = {55, 135, 215}, fillPattern = FillPattern.Solid, extent = {{-6, -22}, {34, -48}}), Rectangle(fillColor = {40, 200, 100}, fillPattern = FillPattern.Solid, extent = {{-100, -92}, {100, -100}}), Text(textColor = {0, 0, 255}, extent = {{-150, 140}, {150, 110}}, textString = "%name"), Rectangle(origin = {-14, 10}, fillColor = {140, 45, 45}, fillPattern = FillPattern.Solid, extent = {{-4, 78}, {32, 56}})}),
        Diagram(coordinateSystem(extent = {{-180, -120}, {120, 120}})));
    end mdl_teststation;
  end Models;

  package Controllers "Control algorithms under test"
    extends Modelica.Icons.Package;
  
    function fcn_swingperiod "Period of the slow swing mode (rope plus rigid load, fixed trolley)"
      extends Modelica.Icons.Function;
      input Modelica.Units.SI.Length l1 "Stretched rope length";
      input Modelica.Units.SI.Length l2 "Hook to load centre of mass";
      input Real k2(unit = "m2") "Load inertia divided by mass";
      output Modelica.Units.SI.Time T_swing;
    protected
      Real b;
      Real lambda "Smaller squared angular frequency";
      constant Real g = Modelica.Constants.g_n;
    algorithm
      b := g*(l1*l2 + l2^2 + k2);
      lambda := (b - sqrt(b^2 - 4*l1*k2*g^2*l2))/(2*l1*k2);
      T_swing := 2*Modelica.Constants.pi/sqrt(lambda);
    end fcn_swingperiod;
  
    block blk_motionprofile "Rest-to-rest move: constant acceleration, cruise, constant braking"
      parameter Modelica.Units.SI.Time t_start = 1 "Start of the move";
      parameter Modelica.Units.SI.Time t_acc "Duration of speed-up and of braking";
      parameter Modelica.Units.SI.Time t_cruise = 0 "Duration at constant speed";
      parameter Modelica.Units.SI.Position s_offset = 0 "Position before the move";
      parameter Modelica.Units.SI.Length s_move "Distance to travel";
      final parameter Modelica.Units.SI.Acceleration a_max = s_move/(t_acc*(t_acc + t_cruise));
      Modelica.Blocks.Interfaces.RealOutput s_ref annotation(
        Placement(transformation(origin = {110, 60}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
      Modelica.Blocks.Interfaces.RealOutput v_ref annotation(
        Placement(transformation(origin = {110, 0}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
      Modelica.Blocks.Interfaces.RealOutput a_ref annotation(
        Placement(transformation(origin = {110, -60}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
    protected
      Modelica.Units.SI.Time tau, tau_end;
    equation
      tau = time - t_start;
      tau_end = 2*t_acc + t_cruise - tau "Time left";
      a_ref = if tau < 0 then 0 else if tau < t_acc then a_max else if tau < t_acc + t_cruise then 0 else if tau_end > 0 then -a_max else 0;
      v_ref = if tau < 0 then 0 else if tau < t_acc then a_max*tau else if tau < t_acc + t_cruise then a_max*t_acc else if tau_end > 0 then a_max*tau_end else 0;
      s_ref = s_offset + (if tau < 0 then 0 else if tau < t_acc then a_max*tau^2/2 else if tau < t_acc + t_cruise then a_max*t_acc*(tau - t_acc/2) else if tau_end > 0 then s_move - a_max*tau_end^2/2 else s_move);
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-100, 100}, {100, -100}}, fillColor = {255, 255, 255}, lineColor = {0, 0, 127}, fillPattern = FillPattern.Solid), Text(extent = {{-90, 40}, {90, 0}}, textString = "profile", textColor = {0, 0, 127}), Text(extent = {{-90, -20}, {90, -55}}, textString = "%t_acc", textColor = {100, 100, 100}), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end blk_motionprofile;
  
    block blk_tracking "Trolley position loop: PD, acceleration feed-forward and force limit"
      parameter Real k_p(unit = "N/m") = 2e4;
      parameter Real k_d(unit = "N.s/m") = 5e3;
      parameter Modelica.Units.SI.Mass m_ff = 700 "Trolley plus load";
      parameter Modelica.Units.SI.Force F_max = 1000 "Drive force limit";
      Modelica.Blocks.Interfaces.RealInput s_ref annotation(
        Placement(transformation(origin = {-120, 80}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
      Modelica.Blocks.Interfaces.RealInput v_ref annotation(
        Placement(transformation(origin = {-120, 40}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
      Modelica.Blocks.Interfaces.RealInput a_ref annotation(
        Placement(transformation(origin = {-120, 0}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
      Modelica.Blocks.Interfaces.RealInput s_trolley annotation(
        Placement(transformation(origin = {-120, -40}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
      Modelica.Blocks.Interfaces.RealOutput F_drive(unit = "N") annotation(
        Placement(transformation(origin = {110, 0}, extent = {{-10, -10}, {10, 10}}, rotation = 0)));
    protected
      Modelica.Blocks.Continuous.Der der_trolley "Exact derivative of the position measurement";
      Modelica.Units.SI.Velocity v_trolley "Derived internally, not an external input";
    equation
      connect(s_trolley, der_trolley.u);
      v_trolley = der_trolley.y;
      F_drive = max(-F_max, min(F_max, k_p*(s_ref - s_trolley) + k_d*(v_ref - v_trolley) + m_ff*a_ref));
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-100, 100}, {100, -100}}, fillColor = {255, 255, 255}, lineColor = {0, 0, 127}, fillPattern = FillPattern.Solid), Text(extent = {{-90, 40}, {90, 0}}, textString = "PD + FF", textColor = {0, 0, 127}), Text(extent = {{-90, -20}, {90, -55}}, textString = "%F_max", textColor = {100, 100, 100}), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end blk_tracking;
  
    partial block ctrl_partial "Interface of a trolley controller: one position input and one force output"
      parameter Modelica.Units.SI.Position x_start = -2;
      parameter Modelica.Units.SI.Position x_target = 2;
      parameter Modelica.Units.SI.Time t_start = 1 "Move command time";
      Modelica.Blocks.Interfaces.RealInput s_trolley annotation(
        Placement(transformation(origin = {-120, 0}, extent = {{-20, -20}, {20, 20}}), iconTransformation(origin = {-110, 0}, extent = {{-10, -10}, {10, 10}})));
      Modelica.Blocks.Interfaces.RealOutput F_drive(unit = "N") annotation(
        Placement(transformation(origin = {120, 0}, extent = {{-20, -20}, {20, 20}}), iconTransformation(origin = {110, 0}, extent = {{-10, -10}, {10, 10}})));
    end ctrl_partial;
  
    block ctrl_fast "As fast as possible: position step into a strong drive"
      extends ctrl_partial;
      parameter Modelica.Units.SI.Force F_max = 2500 "Motor limit, above the 1000 N requirement";
    protected
      Modelica.Blocks.Sources.Step step_position(startTime = t_start, offset = x_start, height = x_target - x_start) annotation(
        Placement(visible = false, transformation(origin = {-44, 16}, extent = {{-4, -4}, {4, 4}})));
      Modelica.Blocks.Sources.Constant zero_speed(k = 0) annotation(
        Placement(visible = false, transformation(origin = {-44, 8}, extent = {{-4, -4}, {4, 4}})));
      Modelica.Blocks.Sources.Constant zero_accel(k = 0) annotation(
        Placement(visible = false, transformation(origin = {-44, 0}, extent = {{-4, -4}, {4, 4}})));
      Controllers.blk_tracking tracking(k_p = 3e3, k_d = 2e3, m_ff = 0, F_max = F_max) annotation(
        Placement(visible = false, transformation(origin = {40, 0}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
    equation
      connect(step_position.y, tracking.s_ref) annotation(
        Line(visible = false, points = {{-40, 16}, {16, 16}}, color = {0, 0, 127}));
      connect(zero_speed.y, tracking.v_ref) annotation(
        Line(visible = false, points = {{-40, 8}, {16, 8}}, color = {0, 0, 127}));
      connect(zero_accel.y, tracking.a_ref) annotation(
        Line(visible = false, points = {{-40, 0}, {16, 0}}, color = {0, 0, 127}));
      connect(s_trolley, tracking.s_trolley) annotation(
        Line(visible = false, points = {{-120, 60}, {-94, 60}, {-94, -80}, {10, -80}, {10, -8}, {16, -8}}, color = {0, 0, 127}, thickness = 0.25));
      connect(tracking.F_drive, F_drive) annotation(
        Line(visible = false, points = {{62, 0}, {92, 0}, {92, 0}, {110, 0}}, color = {0, 0, 127}, thickness = 0.25));
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-100, 100}, {100, -100}}, fillColor = {255, 255, 255}, lineColor = {0, 0, 127}, fillPattern = FillPattern.Solid), Text(extent = {{-90, 40}, {90, 0}}, textString = "FAST", textColor = {0, 0, 127}), Text(extent = {{-90, -20}, {90, -55}}, textString = "step", textColor = {100, 100, 100}), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end ctrl_fast;
  
    block ctrl_smooth "Speed-up and braking each last exactly one swing period"
      extends ctrl_partial;
      parameter Modelica.Units.SI.Mass m_load = 500;
      parameter Modelica.Units.SI.Length L_rope = 3.5 "Unstretched rope length";
      parameter Modelica.Units.SI.TranslationalSpringConstant c_rope = 5e4;
      final parameter Modelica.Units.SI.Time T_swing = fcn_swingperiod(L_rope + m_load*Modelica.Constants.g_n/c_rope, 1.05, (1.8^2 + 1.1^2)/12) "Swing period";
    protected
      Controllers.blk_motionprofile profile(t_start = t_start, t_acc = T_swing, s_offset = x_start, s_move = x_target - x_start) annotation(
        Placement(visible = false, transformation(origin = {-46, 8}, extent = {{-14, -14}, {14, 14}})));
      Controllers.blk_tracking tracking(m_ff = 200 + m_load) annotation(
        Placement(visible = false, transformation(origin = {40, 0}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
    equation
      connect(profile.s_ref, tracking.s_ref) annotation(
        Line(visible = false, points = {{-31, 16}, {16, 16}}, color = {0, 0, 127}));
      connect(profile.v_ref, tracking.v_ref) annotation(
        Line(visible = false, points = {{-31, 8}, {16, 8}}, color = {0, 0, 127}));
      connect(profile.a_ref, tracking.a_ref) annotation(
        Line(visible = false, points = {{-31, 0}, {16, 0}}, color = {0, 0, 127}));
      connect(s_trolley, tracking.s_trolley) annotation(
        Line(visible = false, points = {{-120, 60}, {-94, 60}, {-94, -80}, {10, -80}, {10, -8}, {16, -8}}, color = {0, 0, 127}, thickness = 0.25));
      connect(tracking.F_drive, F_drive) annotation(
        Line(visible = false, points = {{62, 0}, {92, 0}, {92, 0}, {110, 0}}, color = {0, 0, 127}, thickness = 0.25));
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-100, 100}, {100, -100}}, fillColor = {255, 255, 255}, lineColor = {0, 0, 127}, fillPattern = FillPattern.Solid), Text(extent = {{-90, 40}, {90, 0}}, textString = "SMOOTH", textColor = {0, 0, 127}), Text(extent = {{-90, -20}, {90, -55}}, textString = "1 swing", textColor = {100, 100, 100}), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end ctrl_smooth;
  
    block ctrl_inputshaping "ZV input shaping: two half moves, half a swing period apart"
      extends ctrl_partial;
      parameter Modelica.Units.SI.Mass m_load = 500;
      parameter Modelica.Units.SI.Length L_rope = 3.5 "Unstretched rope length";
      parameter Modelica.Units.SI.TranslationalSpringConstant c_rope = 5e4;
      final parameter Modelica.Units.SI.Time T_swing = fcn_swingperiod(L_rope + m_load*Modelica.Constants.g_n/c_rope, 1.05, (1.8^2 + 1.1^2)/12) "Swing period";
      parameter Modelica.Units.SI.Time t_acc = 1.2 "Speed-up time of the unshaped move";
      parameter Modelica.Units.SI.Velocity v_max = 0.8 "Cruise speed of the unshaped move";
      final parameter Modelica.Units.SI.Time t_cruise = (x_target - x_start)/v_max - t_acc;
    protected
      Controllers.blk_motionprofile half_first(t_start = t_start, t_acc = t_acc, t_cruise = t_cruise, s_offset = x_start, s_move = (x_target - x_start)/2) annotation(
        Placement(visible = false, transformation(origin = {-60, 40}, extent = {{-16, -16}, {16, 16}}, rotation = 0)));
      Controllers.blk_motionprofile half_delayed(t_start = t_start + T_swing/2, t_acc = t_acc, t_cruise = t_cruise, s_offset = 0, s_move = (x_target - x_start)/2) annotation(
        Placement(visible = false, transformation(origin = {-60, -20}, extent = {{-16, -16}, {16, 16}}, rotation = 0)));
      Modelica.Blocks.Math.Add sum_s annotation(
        Placement(visible = false, transformation(origin = {-10, 50}, extent = {{-8, -8}, {8, 8}}, rotation = 0)));
      Modelica.Blocks.Math.Add sum_v annotation(
        Placement(visible = false, transformation(origin = {-10, 20}, extent = {{-8, -8}, {8, 8}}, rotation = 0)));
      Modelica.Blocks.Math.Add sum_a annotation(
        Placement(visible = false, transformation(origin = {-10, -10}, extent = {{-8, -8}, {8, 8}})));
      Controllers.blk_tracking tracking(m_ff = 200 + m_load) annotation(
        Placement(visible = false, transformation(origin = {50, 0}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
    equation
      connect(half_first.s_ref, sum_s.u1) annotation(
        Line(visible = false, points = {{-42.4, 49.6}, {-36, 49.6}, {-36, 54.8}, {-19.6, 54.8}}, color = {0, 0, 127}, thickness = 0.25));
      connect(half_delayed.s_ref, sum_s.u2) annotation(
        Line(visible = false, points = {{-42.4, -10.4}, {-28, -10.4}, {-28, 45.2}, {-19.6, 45.2}}, color = {0, 0, 127}, thickness = 0.25));
      connect(half_first.v_ref, sum_v.u1) annotation(
        Line(visible = false, points = {{-42.4, 40}, {-33, 40}, {-33, 24.8}, {-19.6, 24.8}}, color = {0, 0, 127}, thickness = 0.25));
      connect(half_delayed.v_ref, sum_v.u2) annotation(
        Line(visible = false, points = {{-42.4, -20}, {-25, -20}, {-25, 15.2}, {-19.6, 15.2}}, color = {0, 0, 127}, thickness = 0.25));
      connect(half_first.a_ref, sum_a.u1) annotation(
        Line(visible = false, points = {{-42.4, 30.4}, {-30, 30.4}, {-30, -5.2}, {-19.6, -5.2}}, color = {0, 0, 127}));
      connect(half_delayed.a_ref, sum_a.u2) annotation(
        Line(visible = false, points = {{-42.4, -29.6}, {-22, -29.6}, {-22, -14.8}, {-19.6, -14.8}}, color = {0, 0, 127}));
      connect(sum_s.y, tracking.s_ref) annotation(
        Line(visible = false, points = {{-1.2, 50}, {14, 50}, {14, 16}, {26, 16}}, color = {0, 0, 127}, thickness = 0.25));
      connect(sum_v.y, tracking.v_ref) annotation(
        Line(visible = false, points = {{-1.2, 20}, {8, 20}, {8, 8}, {26, 8}}, color = {0, 0, 127}, thickness = 0.25));
      connect(sum_a.y, tracking.a_ref) annotation(
        Line(visible = false, points = {{-1.2, -10}, {14, -10}, {14, 0}, {26, 0}}, color = {0, 0, 127}));
      connect(s_trolley, tracking.s_trolley) annotation(
        Line(visible = false, points = {{-120, 60}, {-94, 60}, {-94, -80}, {20, -80}, {20, -8}, {26, -8}}, color = {0, 0, 127}, thickness = 0.25));
      connect(tracking.F_drive, F_drive) annotation(
        Line(visible = false, points = {{72, 0}, {92, 0}, {92, 0}, {110, 0}}, color = {0, 0, 127}, thickness = 0.25));
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-100, 100}, {100, -100}}, fillColor = {255, 255, 255}, lineColor = {0, 0, 127}, fillPattern = FillPattern.Solid), Text(extent = {{-90, 40}, {90, 0}}, textString = "ZV", textColor = {0, 0, 127}), Text(extent = {{-90, -20}, {90, -55}}, textString = "shaper", textColor = {100, 100, 100}), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end ctrl_inputshaping;
  end Controllers;

  package Additional "3D views and the requirement monitor"
    extends Modelica.Icons.Package;

    model view_structure "Yellow portal frame with foundations"
      outer Modelica.Mechanics.MultiBody.World world;
      Modelica.Mechanics.MultiBody.Interfaces.Frame_a frame_a annotation(
        Placement(transformation(origin = {-100, 0}, extent = {{-16, -16}, {16, 16}}, rotation = 0)));
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape girder(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.6, 6, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 9.2, width = 0.36, height = 0.34, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rail(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.5, 6.21, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 9, width = 0.06, height = 0.12, color = {175, 180, 188}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape stop_left(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.62, 6.34, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.12, width = 0.24, height = 0.36, color = {140, 45, 45}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape sill_left(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.21, 0.36, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.42, width = 0.26, height = 3.6, color = {95, 100, 112}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape saddle_left(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.17, 5.73, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.34, width = 0.2, height = 0.9, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape leg_left_rear(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4, 0.46, -1.55}, lengthDirection = {0, 0.9737, 0.2279}, widthDirection = {1, 0, 0}, length = 5.484, width = 0.24, height = 0.24, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape bogie_left_rear(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.27, 0.3, -1.65}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.54, width = 0.34, height = 0.5, color = {140, 45, 45}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_left_rear_1(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.3, 0.13, -1.78}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.22, height = 0.22, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_left_rear_2(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.3, 0.13, -1.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.22, height = 0.22, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape leg_left_front(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4, 0.46, 1.55}, lengthDirection = {0, 0.9737, -0.2279}, widthDirection = {1, -0, 0}, length = 5.484, width = 0.24, height = 0.24, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape bogie_left_front(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.27, 0.3, 1.65}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.54, width = 0.34, height = 0.5, color = {140, 45, 45}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_left_front_1(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.3, 0.13, 1.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.22, height = 0.22, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_left_front_2(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {-4.3, 0.13, 1.78}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.22, height = 0.22, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape brace_left(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-4, 2.6, -1.07}, lengthDirection = {0, 0, 1}, widthDirection = {0, 1, 0}, length = 2.14, width = 0.12, height = 0.12, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape clevis_left(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {-4, 0.08, -0.3}, lengthDirection = {0, 0, 1}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.16, height = 0.16, color = {175, 180, 188}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape stop_right(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {4.5, 6.34, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.12, width = 0.24, height = 0.36, color = {140, 45, 45}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape sill_right(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {3.79, 0.36, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.42, width = 0.26, height = 3.6, color = {95, 100, 112}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape saddle_right(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {3.83, 5.73, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.34, width = 0.2, height = 0.9, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape leg_right_rear(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {4, 0.46, -1.55}, lengthDirection = {0, 0.9737, 0.2279}, widthDirection = {1, 0, 0}, length = 5.484, width = 0.24, height = 0.24, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape bogie_right_rear(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {3.73, 0.3, -1.65}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.54, width = 0.34, height = 0.5, color = {140, 45, 45}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_right_rear_1(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {3.7, 0.13, -1.78}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.22, height = 0.22, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_right_rear_2(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {3.7, 0.13, -1.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.22, height = 0.22, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape leg_right_front(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {4, 0.46, 1.55}, lengthDirection = {0, 0.9737, -0.2279}, widthDirection = {1, -0, 0}, length = 5.484, width = 0.24, height = 0.24, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape bogie_right_front(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {3.73, 0.3, 1.65}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.54, width = 0.34, height = 0.5, color = {140, 45, 45}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_right_front_1(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {3.7, 0.13, 1.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.22, height = 0.22, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_right_front_2(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {3.7, 0.13, 1.78}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.22, height = 0.22, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape brace_right(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {4, 2.6, -1.07}, lengthDirection = {0, 0, 1}, widthDirection = {0, 1, 0}, length = 2.14, width = 0.12, height = 0.12, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape clevis_right(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {4, 0.08, -0.3}, lengthDirection = {0, 0, 1}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.16, height = 0.16, color = {175, 180, 188}) if world.enableAnimation;
    equation
      frame_a.f = zeros(3);
      frame_a.t = zeros(3);
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(fillColor = {250, 200, 20}, fillPattern = FillPattern.Solid, extent = {{-90, 76}, {90, 62}}), Line(points = {{-70, 62}, {-82, -78}}, color = {230, 170, 0}, thickness = 1), Line(points = {{-70, 62}, {-52, -78}}, color = {230, 170, 0}, thickness = 1), Line(points = {{70, 62}, {82, -78}}, color = {230, 170, 0}, thickness = 1), Line(points = {{70, 62}, {52, -78}}, color = {230, 170, 0}, thickness = 1), Rectangle(fillColor = {95, 100, 112}, fillPattern = FillPattern.Solid, extent = {{-88, -78}, {-46, -90}}), Rectangle(fillColor = {95, 100, 112}, fillPattern = FillPattern.Solid, extent = {{46, -78}, {88, -90}}), Rectangle(origin = {-14, 10}, fillColor = {140, 45, 45}, fillPattern = FillPattern.Solid, extent = {{-4, 78}, {32, 56}}), Line(origin = {-12, 0}, points = {{12, 66}, {12, -20}}, color = {40, 40, 40}, thickness = 0.5), Text(textColor = {0, 0, 255}, extent = {{-150, 140}, {150, 110}}, textString = "%name"), Ellipse(origin = {0, -23}, extent = {{-5, 3}, {5, -3}})}));
    end view_structure;

    model view_trolley "Trolley with drum, motor and sheave"
      outer Modelica.Mechanics.MultiBody.World world;
      Modelica.Mechanics.MultiBody.Interfaces.Frame_a frame_a annotation(
        Placement(transformation(origin = {-100, 0}, extent = {{-16, -16}, {16, 16}}, rotation = 0)));
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape carriage(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.55, 0.42, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 1.1, width = 0.24, height = 0.66, color = {140, 45, 45}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape motor(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.41, 0.66, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.46, width = 0.24, height = 0.42, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape drum(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {0.28, 0.66, -0.28}, lengthDirection = {0, 0, 1}, widthDirection = {0, 1, 0}, length = 0.56, width = 0.28, height = 0.28, color = {175, 180, 188}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape vent_1(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.41, 0.42, 0.335}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.1, width = 0.14, height = 0.02, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape vent_2(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.17, 0.42, 0.335}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.1, width = 0.14, height = 0.02, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape vent_3(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.07, 0.42, 0.335}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.1, width = 0.14, height = 0.02, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape vent_4(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.31, 0.42, 0.335}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.1, width = 0.14, height = 0.02, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_a(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.4, 0.31, -0.3}, lengthDirection = {0, 0, 1}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.18, height = 0.18, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape wheel_b(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {0.4, 0.31, -0.3}, lengthDirection = {0, 0, 1}, widthDirection = {0, 1, 0}, length = 0.6, width = 0.18, height = 0.18, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape cheek_rear(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.25, 0.02, -0.27}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.5, width = 0.6, height = 0.06, color = {140, 45, 45}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape cheek_front(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.25, 0.02, 0.27}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.5, width = 0.6, height = 0.06, color = {140, 45, 45}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape sheave(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {0, -0.3, -0.27}, lengthDirection = {0, 0, 1}, widthDirection = {0, 1, 0}, length = 0.54, width = 0.16, height = 0.16, color = {175, 180, 188}) if world.enableAnimation;
    equation
      frame_a.f = zeros(3);
      frame_a.t = zeros(3);
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-80, 20}, {80, -30}}, fillColor = {140, 45, 45}, lineColor = {0, 0, 0}, fillPattern = FillPattern.Solid), Rectangle(extent = {{-40, 60}, {30, 20}}, fillColor = {45, 45, 52}, lineColor = {0, 0, 0}, fillPattern = FillPattern.Solid), Ellipse(extent = {{-70, -30}, {-30, -70}}, fillColor = {45, 45, 52}, fillPattern = FillPattern.Solid), Ellipse(extent = {{30, -30}, {70, -70}}, fillColor = {45, 45, 52}, fillPattern = FillPattern.Solid), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end view_trolley;

    model view_containershape "Corrugated container with slings"
      outer Modelica.Mechanics.MultiBody.World world;
      Modelica.Mechanics.MultiBody.Interfaces.Frame_a frame_a annotation(
        Placement(transformation(origin = {-100, 0}, extent = {{-16, -16}, {16, 16}}), iconTransformation(origin = {0, 106}, extent = {{-20, -20}, {20, 20}}, rotation = -90)));
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape hook_block(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.11, 0, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.22, width = 0.2, height = 0.18, color = {250, 200, 20}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape shell(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.86, -1.05, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 1.72, width = 1.02, height = 1.02, color = {55, 135, 215}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape sling_1(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {0, -0.08, 0}, lengthDirection = {-0.793, -0.3965, -0.4626}, widthDirection = {-0.4472, 0.8944, 0}, length = 1.059, width = 0.035, height = 0.035, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape post_1(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.905, -1.05, -0.51}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.09, width = 1.1, height = 0.09, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape sling_2(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {0, -0.08, 0}, lengthDirection = {-0.793, -0.3965, 0.4626}, widthDirection = {-0.4472, 0.8944, 0}, length = 1.059, width = 0.035, height = 0.035, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape post_2(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.905, -1.05, 0.51}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.09, width = 1.1, height = 0.09, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape sling_3(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {0, -0.08, 0}, lengthDirection = {0.793, -0.3965, -0.4626}, widthDirection = {-0.4472, -0.8944, 0}, length = 1.059, width = 0.035, height = 0.035, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape post_3(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.815, -1.05, -0.51}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.09, width = 1.1, height = 0.09, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape sling_4(shapeType = "cylinder", r = frame_a.r_0, R = frame_a.R, r_shape = {0, -0.08, 0}, lengthDirection = {0.793, -0.3965, 0.4626}, widthDirection = {-0.4472, -0.8944, 0}, length = 1.059, width = 0.035, height = 0.035, color = {45, 45, 52}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape post_4(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.815, -1.05, 0.51}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.09, width = 1.1, height = 0.09, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rail_top_rear(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.9, -0.54, -0.51}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 1.8, width = 0.09, height = 0.09, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rail_top_front(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.9, -0.54, 0.51}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 1.8, width = 0.09, height = 0.09, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape end_top_left(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.905, -0.54, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.09, width = 0.09, height = 1.1, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape end_top_right(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.815, -0.54, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.09, width = 0.09, height = 1.1, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rail_bottom_rear(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.9, -1.56, -0.51}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 1.8, width = 0.09, height = 0.09, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rail_bottom_front(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.9, -1.56, 0.51}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 1.8, width = 0.09, height = 0.09, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape end_bottom_left(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.905, -1.56, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.09, width = 0.09, height = 1.1, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape end_bottom_right(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.815, -1.56, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.09, width = 0.09, height = 1.1, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_rear_1(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.695, -1.05, -0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_front_1(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.695, -1.05, 0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_rear_2(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.475, -1.05, -0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_front_2(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.475, -1.05, 0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_rear_3(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.255, -1.05, -0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_front_3(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.255, -1.05, 0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_rear_4(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.035, -1.05, -0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_front_4(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {-0.035, -1.05, 0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_rear_5(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.185, -1.05, -0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_front_5(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.185, -1.05, 0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_rear_6(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.405, -1.05, -0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_front_6(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.405, -1.05, 0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_rear_7(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.625, -1.05, -0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rib_front_7(shapeType = "box", r = frame_a.r_0, R = frame_a.R, r_shape = {0.625, -1.05, 0.52}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = 0.07, width = 0.92, height = 0.03, color = {30, 90, 160}) if world.enableAnimation;
    equation
      frame_a.f = zeros(3);
      frame_a.t = zeros(3);
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Line(points = {{0, 100}, {-60, 20}}, thickness = 0.5), Line(points = {{0, 100}, {60, 20}}, thickness = 0.5), Rectangle(fillColor = {55, 135, 215}, fillPattern = FillPattern.Solid, extent = {{-70, 20}, {70, -70}}), Line(points = {{-45, 10}, {-45, -60}}, color = {30, 90, 160}, thickness = 1), Line(points = {{-15, 10}, {-15, -60}}, color = {30, 90, 160}, thickness = 1), Line(points = {{15, 10}, {15, -60}}, color = {30, 90, 160}, thickness = 1), Line(points = {{45, 10}, {45, -60}}, color = {30, 90, 160}, thickness = 1), Text(origin = {0, -210}, textColor = {0, 0, 255}, extent = {{-150, 140}, {150, 110}}, textString = "%name")}));
    end view_containershape;

    model view_target "Coloured square on the floor marking the target"
      outer Modelica.Mechanics.MultiBody.World world;
      parameter Modelica.Units.SI.Position r_target[3] = {0, 0, 0} "Centre of the square on the floor";
      parameter Modelica.Units.SI.Length L_side = 2 "Side length";
      input Modelica.Mechanics.MultiBody.Types.Color color = {40, 200, 100} "Colour" annotation(
        Dialog);
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape plate(shapeType = "box", r_shape = r_target + {-L_side/2, 0.02, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = L_side, width = 0.03, height = L_side, color = color) if world.enableAnimation;
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-80, 80}, {80, -80}}, fillColor = {40, 200, 100}, lineColor = {0, 0, 0}, fillPattern = FillPattern.Solid), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end view_target;

    model view_loadshadow "Grey disc on the floor below the load"
      outer Modelica.Mechanics.MultiBody.World world;
      input Modelica.Units.SI.Position x "World x position of the load" annotation(
        Dialog);
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape disc(shapeType = "cylinder", r_shape = {x, 0.04, 0}, lengthDirection = {0, 1, 0}, widthDirection = {1, 0, 0}, length = 0.02, width = 1.3, height = 1.3, color = {125, 135, 150}) if world.enableAnimation;
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Ellipse(extent = {{-90, 40}, {90, -40}}, fillColor = {125, 135, 150}, fillPattern = FillPattern.Solid), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end view_loadshadow;

    model view_floor "Ground slab with crane rails"
      outer Modelica.Mechanics.MultiBody.World world;
      parameter Modelica.Units.SI.Length L_floor = 16 "Size along x";
      parameter Modelica.Units.SI.Position x_rails[:] = {-4, 4} "World x position of each rail";
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape slab(shapeType = "box", r_shape = {-L_floor/2, -0.12, 0}, lengthDirection = {1, 0, 0}, widthDirection = {0, 1, 0}, length = L_floor, width = 0.2, height = 12, color = {215, 222, 232}) if world.enableAnimation;
      Modelica.Mechanics.MultiBody.Visualizers.Advanced.Shape rails[size(x_rails, 1)](each shapeType = "box", r_shape = {{x_rails[i], 0, -6} for i in 1:size(x_rails, 1)}, each lengthDirection = {0, 0, 1}, each widthDirection = {1, 0, 0}, each length = 12, each width = 0.14, each height = 0.04, each color = {150, 155, 165}) if world.enableAnimation;
      annotation(
        Icon(coordinateSystem(preserveAspectRatio = true, extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-100, -10}, {100, -40}}, fillColor = {215, 222, 232}, lineColor = {0, 0, 0}, fillPattern = FillPattern.Solid), Text(extent = {{-150, 140}, {150, 110}}, textString = "%name", textColor = {0, 0, 255})}));
    end view_floor;
  end Additional;

  package Testbenches "One testbench per control algorithm"
    extends Modelica.Icons.ExamplesPackage;

    model tb_fast_movement "Algorithm 1: fast step move (load swings)"
      extends Modelica.Icons.Example;
      parameter Modelica.Units.SI.Position x_start = -2 "Trolley start from mid-span";
      parameter Modelica.Units.SI.Position x_target = 2 "Target from mid-span";
      inner Modelica.Mechanics.MultiBody.World world(animateWorld = false, animateGravity = false) annotation(
        Placement(transformation(origin = {-90, 70}, extent = {{-10, -10}, {10, 10}})));
      Additional.view_floor floor annotation(
        Placement(transformation(origin = {-50, 64}, extent = {{-10, -10}, {10, 10}})));
      Controllers.ctrl_fast ctrl(x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {-40, 0}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
      Models.mdl_teststation station(x_station = 0, x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {34, 0}, extent = {{-30, -30}, {30, 30}})));
    equation
      connect(ctrl.F_drive, station.F_drive) annotation(
        Line(points = {{-18, 0}, {18, 0}}, color = {0, 0, 127}));
    connect(station.s_trolley, ctrl.s_trolley) annotation(
        Line(points = {{62, 0}, {80, 0}, {80, 40}, {-80, 40}, {-80, 0}, {-62, 0}}, color = {0, 0, 127}));
      annotation(
        experiment(StartTime = 0, StopTime = 12, Tolerance = 1e-6, Interval = 0.02),
        Diagram(coordinateSystem(extent = {{-100, -50}, {100, 80}})));
    end tb_fast_movement;

    model tb_smoothed_command "Algorithm 2: speed-up lasts one swing"
      extends Modelica.Icons.Example;
      parameter Modelica.Units.SI.Position x_start = -2 "Trolley start from mid-span";
      parameter Modelica.Units.SI.Position x_target = 2 "Target from mid-span";
      inner Modelica.Mechanics.MultiBody.World world(animateWorld = false, animateGravity = false) annotation(
        Placement(transformation(origin = {-90, 70}, extent = {{-10, -10}, {10, 10}})));
      Additional.view_floor floor annotation(
        Placement(transformation(origin = {-50, 64}, extent = {{-10, -10}, {10, 10}})));
      Controllers.ctrl_smooth ctrl(x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {-40, 0}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
      Models.mdl_teststation station(x_station = 0, x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {34, 0}, extent = {{-30, -30}, {30, 30}})));
    equation
      connect(ctrl.F_drive, station.F_drive) annotation(
        Line(points = {{-18, 0}, {18, 0}}, color = {0, 0, 127}));
  connect(station.s_trolley, ctrl.s_trolley) annotation(
        Line(points = {{62, 0}, {80, 0}, {80, 40}, {-80, 40}, {-80, 0}, {-62, 0}}, color = {0, 0, 127}));
      annotation(
        experiment(StartTime = 0, StopTime = 12, Tolerance = 1e-6, Interval = 0.02),
        Diagram(coordinateSystem(extent = {{-100, -50}, {100, 80}})));
    end tb_smoothed_command;

    model tb_input_shaping "Algorithm 3: ZV input shaping"
      extends Modelica.Icons.Example;
      parameter Modelica.Units.SI.Position x_start = -2 "Trolley start from mid-span";
      parameter Modelica.Units.SI.Position x_target = 2 "Target from mid-span";
      inner Modelica.Mechanics.MultiBody.World world(animateWorld = false, animateGravity = false) annotation(
        Placement(transformation(origin = {-90, 70}, extent = {{-10, -10}, {10, 10}})));
      Additional.view_floor floor annotation(
        Placement(transformation(origin = {-50, 64}, extent = {{-10, -10}, {10, 10}})));
      Controllers.ctrl_inputshaping ctrl(x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {-40, 0}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
      Models.mdl_teststation station(x_station = 0, x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {34, 0}, extent = {{-30, -30}, {30, 30}})));
    equation
      connect(ctrl.F_drive, station.F_drive) annotation(
        Line(points = {{-18, 0}, {18, 0}}, color = {0, 0, 127}));
  connect(station.s_trolley, ctrl.s_trolley) annotation(
        Line(points = {{62, 0}, {80, 0}, {80, 40}, {-80, 40}, {-80, 0}, {-62, 0}}, color = {0, 0, 127}));
      annotation(
        experiment(StartTime = 0, StopTime = 12, Tolerance = 1e-6, Interval = 0.02),
        Diagram(coordinateSystem(extent = {{-100, -50}, {100, 80}})));
    end tb_input_shaping;

    model tb_comparison "All three side by side: left fast, middle smooth, right shaped"
      extends Modelica.Icons.Example;
      parameter Modelica.Units.SI.Position x_start = -2 "Trolley start from mid-span";
      parameter Modelica.Units.SI.Position x_target = 2 "Target from mid-span";
      inner Modelica.Mechanics.MultiBody.World world(animateWorld = false, animateGravity = false) annotation(
        Placement(transformation(origin = {-90, 170}, extent = {{-10, -10}, {10, 10}})));
      Additional.view_floor floor(L_floor = 36, x_rails = {-16, -8, -4, 4, 8, 16}) annotation(
        Placement(transformation(origin = {-50, 164}, extent = {{-10, -10}, {10, 10}})));
      Controllers.ctrl_fast ctrl_fast(x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {-40, 90}, extent = {{-20, -20}, {20, 20}}, rotation = 0)));
      Models.mdl_teststation station_fast(x_station = -12, x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {30, 90}, extent = {{-30, -30}, {30, 30}})));
      Controllers.ctrl_smooth ctrl_smooth(x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {-42, -10}, extent = {{-20, -20}, {20, 20}})));
      Models.mdl_teststation station_smooth(x_station = 0, x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {30, -10}, extent = {{-30, -30}, {30, 30}})));
      Controllers.ctrl_inputshaping ctrl_shaped(x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {-42, -110}, extent = {{-20, -20}, {20, 20}})));
      Models.mdl_teststation station_shaped(x_station = 12, x_start = x_start, x_target = x_target) annotation(
        Placement(transformation(origin = {30, -110}, extent = {{-30, -30}, {30, 30}})));
    equation
      connect(ctrl_fast.F_drive, station_fast.F_drive) annotation(
        Line(points = {{-18, 90}, {14, 90}}, color = {0, 0, 127}));
      connect(ctrl_smooth.F_drive, station_smooth.F_drive) annotation(
        Line(points = {{-20, -10}, {14, -10}}, color = {0, 0, 127}));
      connect(ctrl_shaped.F_drive, station_shaped.F_drive) annotation(
        Line(points = {{-20, -110}, {14, -110}}, color = {0, 0, 127}));
  connect(station_smooth.s_trolley, ctrl_smooth.s_trolley) annotation(
        Line(points = {{58, -10}, {80, -10}, {80, 40}, {-80, 40}, {-80, -10}, {-64, -10}}, color = {0, 0, 127}));
  connect(station_fast.s_trolley, ctrl_fast.s_trolley) annotation(
        Line(points = {{58, 90}, {80, 90}, {80, 140}, {-80, 140}, {-80, 90}, {-62, 90}}, color = {0, 0, 127}));
  connect(station_shaped.s_trolley, ctrl_shaped.s_trolley) annotation(
        Line(points = {{58, -110}, {80, -110}, {80, -60}, {-80, -60}, {-80, -110}, {-64, -110}}, color = {0, 0, 127}));
      annotation(
        experiment(StartTime = 0, StopTime = 12, Tolerance = 1e-6, Interval = 0.02),
  Diagram(coordinateSystem(extent = {{-100, -160}, {100, 180}})),
  Icon(coordinateSystem(extent = {{-100, -160}, {100, 180}})));
    end tb_comparison;
  end Testbenches;
  annotation(
    uses(Modelica(version = "4.0.0")),
    version = "2.0.0",
    Documentation(info = "<html><p><b>pkg_gantrycrane</b>: simulate a <code>Testbenches.tb_*</code> model and open the animation. Requirements: GC-1 load within 0.1 m of target from 10 s, GC-2 swing within 5 deg, GC-3 drive force within 1000 N.</p></html>"));
end pkg_gantrycrane;
