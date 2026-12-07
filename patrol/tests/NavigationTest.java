package org.embeddedcars.patrol;

import java.io.*;
import java.util.*;

public final class NavigationTest {
    static Frame frame(int x, int y, int heading, long t, int front, int left, int right) {
        Frame f = new Frame();
        f.x = x;
        f.y = y;
        f.angle = heading;
        int[] mm = {front, left, right}, angle = {0, 35, -35};
        for (int i = 0; i < 3; i++) {
            Frame.Ray r = new Frame.Ray();
            r.mm = mm[i];
            r.stamp = t;
            r.x = x;
            r.y = y;
            r.angle = heading + angle[i];
            f.rays[i] = r;
        }
        return f;
    }
    static void mapping() {
        Grid g = new Grid();
        Frame f = frame(0, 0, 0, 1, 1000, -1, -1);
        g.accept(f);
        assert g.evidence[Grid.cell(1000, 0)] == 3;
        assert g.evidence[Grid.cell(600, 0)] < 0;
        g.accept(f);
        assert g.evidence[Grid.cell(1000, 0)] == 3;
        g.accept(frame(0, 0, 0, 2, -1, -1, -1));
        assert g.evidence[Grid.cell(0, 800)] == 0;
        Frame staggered = frame(0, 0, 0, 2, 800, -1, -1);
        staggered.rays[0].stamp = 3;
        int before = g.evidence[Grid.cell(800, 0)];
        g.accept(staggered);
        assert g.evidence[Grid.cell(800, 0)] == before + 3;
        g.accept(staggered);
        assert g.evidence[Grid.cell(800, 0)] == before + 3;
        g = new Grid();
        g.accept(frame(0, 0, 0, 2, -1, -1, -1));
        // Synthetic stable vertical wall: correct normal error only.
        for (int y = -5; y <= 5; y++) g.evidence[Grid.cell(1000, y * 200)] = 8;
        g.accept(frame(200, 200, 0, 3, 950, -1, -1));
        assert g.x < 180 && g.x > 99 && Math.abs(g.y - 200) < 1;
        assert g.fix.equals("超声墙面校正");
        // Two distinct, perpendicular landmarks in the same scan.
        Grid corner = new Grid();
        corner.accept(frame(0, 0, 0, 0, -1, -1, -1));
        for (int i = -14; i <= 14; i++) {
            corner.evidence[Grid.cell(3000, i * 200)] = 8;
            corner.evidence[Grid.cell(i * 200, 1000)] = 8;
        }
        corner.accept(frame(300, 200, 0, 1, 2850, 1550, -1));
        assert corner.fix.equals("超声双向校正") && corner.x < 300 && corner.y < 200;

        Grid crossing = new Grid();
        crossing.accept(frame(0, 0, 0, 1, -1, -1, -1));
        for (int y = -5; y <= 5; y++) crossing.evidence[Grid.cell(1000, y * 200)] = 8;
        int predicted = Grid.cell(400, 0);
        crossing.evidence[predicted] = 8;
        crossing.accept(frame(315, 0, 0, 2, 790, -1, -1));
        assert Grid.cell(crossing.x, crossing.y) == Grid.cell(200, 0);
        assert crossing.visited[Grid.cell(200, 0)] && !crossing.visited[predicted];
        assert crossing.evidence[predicted] >= 2;
    }
    static void paths() {
        Grid g = new Grid();
        int origin = Grid.cell(0, 0), goal = Grid.cell(2000, 0);
        assert g.plan(origin, goal, false, false).isEmpty();
        for (int x = -400; x <= 2400; x += 200)
            for (int y = -1000; y <= 1000; y += 200) g.evidence[Grid.cell(x, y)] = -5;
        g.evidence[Grid.cell(1000, 0)] = 8;
        List<Integer> route = g.plan(origin, goal, false, false);
        assert !route.isEmpty() && route.get(route.size() - 1) == goal;
        assert route.stream().anyMatch(p -> Math.abs(Grid.yOf(p)) >= 400);
        for (int id : route) assert g.clear(id);
        int frontier = g.plan(origin, -1, true, false).get(0);
        assert g.clear(frontier);
        Pilot p = new Pilot();
        Frame f = frame(0, 0, 0, 1, 1500, 1000, 1000);
        p.goals.add(goal);
        p.start(Pilot.Mode.ROUTE, g, 1);
        assert p.step(g, f, 10) == 'F';
        f.rays[0].mm = 490;
        assert p.step(g, f, 100) == 'F';
        f.rays[0].mm = 410;
        assert p.step(g, f, 200) == 'S';
        assert p.step(g, f, 300) != 'F'; // previous approach excluded
        f.rays[1].mm = -1;
        f.rays[0].mm = -1;
        p.step(g, f, 500);
        p.step(g, f, 4100);
        assert p.mode == Pilot.Mode.IDLE;

        Pilot narrow = new Pilot();
        Frame wall = frame(0, 0, 0, 5, 410, 210, 210);
        narrow.goals.add(goal);
        narrow.start(Pilot.Mode.ROUTE, g, 500);
        narrow.path.add(Grid.cell(200, 0));
        g.evidence[Grid.cell(400, 0)] = -5;
        assert narrow.step(g, wall, 510) == 'S';
        assert narrow.step(g, wall, 520) == 'S';
    }

    static void narrowCorridor() {
        Grid g = new Grid();
        for (int x = 0; x <= 800; x += Grid.CELL) {
            g.evidence[Grid.cell(x, 0)] = -4;
            g.evidence[Grid.cell(x, 200)] = g.evidence[Grid.cell(x, -200)] = 8;
        }
        assert !g.clearTurn(200);
        assert g.plan(Grid.cell(0, 0), Grid.cell(800, 0), false, false).isEmpty();
        Pilot p = new Pilot();
        p.goals.add(Grid.cell(800, 0));
        p.start(Pilot.Mode.ROUTE, g, 1);
        Frame f = frame(0, 0, 0, 5, 1500, 260, 260);
        assert p.step(g, f, 10) == 'F'; // Estimated chassis gaps both around 7.5 cm.
        assert p.wireCommand(g, 'F').equals("G 800 0");
        f.rays[1].mm = -1;
        assert p.step(g, f, 100) == 'F'; // One observed wall is enough for straight motion.
        f.rays[2].mm = 210;
        assert p.step(g, f, 200) == 'S';

        Grid corner = new Grid();
        Pilot turn = new Pilot();
        turn.goals.add(Grid.cell(400, 400));
        turn.start(Pilot.Mode.SURVEY, corner, 1);
        turn.path.add(Grid.cell(200, 0));
        turn.path.add(Grid.cell(400, 0));
        turn.path.add(Grid.cell(400, 200));
        turn.path.add(Grid.cell(400, 400));
        f = frame(0, 0, 0, 5, 1500, 900, 900);
        assert turn.step(corner, f, 10) == 'F';
        assert turn.wireCommand(corner, 'F').equals("G 400 0");
        corner.x = 150;
        assert turn.step(corner, f, 15) == 'F';
        corner.x = 370;
        assert turn.step(corner, f, 20) == 'L';
        corner.evidence[Grid.cell(400, -200)] = 8;
        assert turn.step(corner, f, 30) == 'S'; // Obstacle in the body sweep, outside the front beam.
    }

    static void peripheralFrames() {
        String[] legacy = new String[64];
        Arrays.fill(legacy, "0");
        legacy[0] = "T";
        legacy[1] = "42";
        legacy[46] = "S";
        String line = String.join(" ", legacy);
        assert !Frame.parse(line, 42).peripherals && Frame.parse(line, 42).parked();
        legacy[44] = "30";
        assert !Frame.parse(String.join(" ", legacy), 42).parked();
        legacy[44] = "0";
        legacy[46] = "D";
        assert !Frame.parse(String.join(" ", legacy), 42).parked();
        Frame fixed = Frame.parse(line + " 2 1 20", 42);
        assert fixed.peripherals && fixed.sonarEnabled && fixed.servoMode == 2 && fixed.scanEpoch == 20;
        Frame off = Frame.parse(line + " 4 0 21", 42);
        assert !off.sonarEnabled && off.servoMode == 4 && off.scanEpoch == 21;
        Frame diagnostic = Frame.parse(line + " 0 1 22 196609 2 3", 42);
        assert diagnostic.diagnostics && diagnostic.peripherals && diagnostic.imuDiag == 196609 &&
            diagnostic.imuReconfigs == 2 && diagnostic.imuBusResets == 3;
        try {
            Frame.parse(line + " 4 1 21", 42);
            throw new AssertionError("Off mode accepted with sonar enabled");
        } catch (IllegalArgumentException expected) {}
        legacy[46] = "S";
        legacy[5] = "-12450";
        legacy[52] = "-25";
        String reply = String.join(" ", legacy) + " 1 1 23 0 0 0";
        Frame angle = Frame.parse(reply, 42, "P M -25");
        assert angle.angle == -12 && angle.fixedSonarAt(-25) && !angle.rawSonar;
        assert !angle.fixedSonarAt(25);

        legacy[7] = "1627";
        reply = String.join(" ", legacy) + " 1 1 23 0 0 0 9487 0 0 65";
        Frame raw = Frame.parse(reply, 42, "P O");
        assert raw.parked() && raw.diagnostics && raw.rawSonar && raw.sonarFlags == 65;
        assert raw.angle == -12 && raw.rays[0].mm == 1627 && raw.servo == -25;
    }

    /* Same app pilot and parser, driven by accelerated native simulation. */
    static void serve(String mission) throws Exception {
        BufferedReader in = new BufferedReader(new InputStreamReader(System.in));
        Grid grid = new Grid();
        Pilot pilot = new Pilot();
        String s;
        int tick = 0;
        boolean started = false;
        while ((s = in.readLine()) != null) {
            Frame f = Frame.parse(s, 42);
            grid.accept(f);
            if (!started && tick >= 7) {
                if (!mission.equals("explore"))
                    pilot.goals.add(Grid.cell(mission.equals("route") ? 800 : 1600, 0));
                pilot.start(
                    mission.equals("explore") ? Pilot.Mode.EXPLORE : Pilot.Mode.SURVEY, grid, tick * 100L);
                started = true;
            }
            char cmd = pilot.step(grid, f, tick * 100L);
            System.out.println(
                pilot.wireCommand(grid, cmd) + "|" + Math.round(grid.x) + "|" + pilot.status);
            System.out.flush();
            tick++;
        }
    }
    static void visualMapping() {
        VisionGrid survey = new VisionGrid();
        VisionGrid.Basis facing = new VisionGrid.Basis(2, .1f, 3, 2, 2);
        int origin = Grid.cell(0, 0), ahead = Grid.cell(200, 0), left = Grid.cell(200, 200);
        assert facing.cell(1.8f, 2.8f) == left;
        for (int i = 0; i < 2; ++i) {
            survey.observe(facing, 2, .10f, 3, 255);
            survey.observe(facing, 2, .10f, 2.8f, 255);
            survey.observe(facing, 1.8f, .10f, 2.8f, 255);
            survey.observe(facing, 2.4f, .80f, 2.8f, 255);
            assert survey.snapshot()[left] == 0;
            survey.finishFrame();
        }
        byte[] cells = survey.snapshot();
        assert cells[origin] < 0 && cells[ahead] < 0 && cells[left] < 0;
        assert cells[Grid.cell(200, -400)] == 0;
        survey.observe(facing, 1.8f, .22f, 2.8f, 255);
        survey.observe(facing, 1.8f, .22f, 2.8f, 255);
        survey.finishFrame();
        assert survey.snapshot()[left] == 0;
        survey.observe(facing, 1.8f, .22f, 2.8f, 255);
        survey.finishFrame(.15f, 0);
        assert survey.snapshot()[left] >= 2;

        VisionGrid speck = new VisionGrid();
        speck.observe(facing, 2, .15f, 3, 255);
        speck.finishFrame(0, 0);
        for (int i = 0; i < 3; i++) {
            for (int pixel = -1; pixel <= 1; ++pixel)
                speck.observe(facing, 2 + pixel * .02f, .10f, 3, 255);
            speck.finishFrame(i * .15f, 0);
            assert speck.snapshot()[origin] == (i == 2 ? -8 : 0);
        }

        VisionGrid weak = new VisionGrid();
        for (int frame = 0; frame < 6; ++frame) {
            weak.observe(facing, 2, .10f, 3, 100);
            weak.observe(facing, 2, .10f, 3, 100);
            weak.finishFrame();
        }
        assert weak.snapshot()[origin] == 0;
        for (int frame = 0; frame < 4; ++frame) {
            for (int pixel = -1; pixel <= 1; ++pixel)
                weak.observe(facing, 2 + pixel * .02f, .10f, 3, 100);
            weak.finishFrame();
            assert frame == 3 ? weak.snapshot()[origin] < 0 : weak.snapshot()[origin] == 0;
        }

        VisionGrid preview = new VisionGrid();
        for (int frame = 0; frame < 2; ++frame) {
            for (int pixel = 0; pixel < 4; ++pixel) {
                preview.observePreview(facing, 2 + pixel * .01f, .1f, 3);
                preview.observePreview(facing, 2 + pixel * .01f, .1f, 2.8f);
            }
            preview.finishFrame();
        }
        byte[] tentative = preview.snapshot();
        assert tentative[origin] == Grid.VISUAL_PREVIEW && tentative[ahead] == Grid.VISUAL_PREVIEW;
        assert !Grid.visualStartReady(tentative, origin);
        Grid draft = new Grid();
        draft.visionReference = true;
        System.arraycopy(tentative, 0, draft.evidence, 0, tentative.length);
        assert !draft.passable(ahead) && draft.plan(origin, ahead, false, false).isEmpty();
        Pilot draftPilot = new Pilot();
        draftPilot.goals.add(ahead);
        draftPilot.start(Pilot.Mode.ROUTE, draft, 5);
        assert draftPilot.mode == Pilot.Mode.IDLE;

        Grid g = new Grid();
        g.visionReference = true;
        System.arraycopy(survey.snapshot(), 0, g.evidence, 0, g.evidence.length);
        g.accept(frame(1000, 500, 90, 1, 200, 1600, 1600));
        assert g.evidence[ahead] < 0 && g.evidence[left] >= 2;
        assert Math.hypot(g.x, g.y) < 1e-6;
        assert g.waypoint(ahead).equals("G 1000 700");
        assert g.plan(origin, ahead, false, false, false).equals(Collections.singletonList(ahead));
        assert !g.clearTurn(200);
        assert !g.passable(Grid.cell(400, 0));

        Pilot p = new Pilot();
        p.goals.add(Grid.cell(800, 0));
        p.start(Pilot.Mode.ROUTE, g, 10);
        assert p.step(g, frame(1000, 500, 90, 2, 2000, 2000, 2000), 20) == 'S';
        assert p.mode == Pilot.Mode.IDLE;
    }

    static void supplementVisualMap() {
        int origin = Grid.cell(0, 0), ahead = Grid.cell(200, 0);
        int left = Grid.cell(0, 200), far = Grid.cell(800, 0), blocked = Grid.cell(0, -200);
        byte[] old = new byte[Grid.N * Grid.N];
        old[origin] = 8;
        old[ahead] = -8;
        old[far] = Grid.VISUAL_PREVIEW;
        old[blocked] = 8;
        VisionGrid supplement = new VisionGrid(old);
        VisionGrid.Basis basis = new VisionGrid.Basis(0, 0, 0, 1, 0);
        assert Arrays.equals(old, supplement.snapshot());
        for (int view = 0; view < 4; view++) {
            for (int point = 0; point < 4; point++) {
                supplement.observe(basis, point * .02f, 0, 0, 100);
                supplement.observePreview(basis, point * .02f, 0, 0);
                supplement.observe(basis, point * .02f, 0, .2f, 255);
            }
            supplement.observe(basis, 0, .18f, .2f, 255);
            supplement.finishFrame(view * .12f, 0);
        }
        assert supplement.snapshot()[origin] == 8;
        assert supplement.snapshot()[blocked] >= 2;
        assert supplement.snapshot()[ahead] == -8 && supplement.snapshot()[far] == Grid.VISUAL_PREVIEW;

        float[] viewpoints = {0, 0, .12f, .04f, .24f};
        for (int i = 0; i < viewpoints.length; ++i) {
            for (int point = 0; point < 3; point++)
                supplement.observe(basis, point * .02f, 0, 0, 255);
            supplement.observe(basis, 0, 0, -.2f, 255);
            supplement.finishFrame(viewpoints[i], 0);
            assert (supplement.snapshot()[origin] < 0) == (i == viewpoints.length - 1);
        }
        byte[] updated = supplement.snapshot();
        assert updated[left] < 0 && updated[ahead] == -8 && updated[far] == Grid.VISUAL_PREVIEW;
        assert updated[blocked] >= 2 && Grid.visualStartReady(updated, origin);
        assert old[origin] == 8;
        supplement.observe(basis, .20f, .18f, 0, 255);
        supplement.finishFrame(.36f, 0);
        assert supplement.snapshot()[ahead] == 0;
        supplement.observe(basis, 0, .18f, 0, 255);
        supplement.finishFrame(.48f, 0);
        assert supplement.snapshot()[origin] >= 2;
    }

    static void validateDepthAgainstGround() {
        VisionGrid.Basis shortHeading = new VisionGrid.Basis(0, 0, 0, .25f, 0);
        assert shortHeading.cell(.2f, 0) == Grid.cell(200, 0);
        assert !VisionGrid.depthAgreesWithFloor(12, 8, 32392, 0);
        assert !VisionGrid.depthAgreesWithFloor(12, 0, 1, 4883);
        assert VisionGrid.depthAgreesWithFloor(12, 300, 30, 0);
        assert VisionGrid.depthAgreesWithFloor(0, 0, 100, 0);
        VisionGrid.Basis basis = new VisionGrid.Basis(0, 0, 0, 1, 0);
        int origin = Grid.cell(0, 0), ahead = Grid.cell(200, 0);
        VisionGrid survey = new VisionGrid();
        for (int i = 0; i < 4; i++) {
            survey.observePlane(basis, 0, 0, true, 0, 0);
            survey.observePlane(basis, .2f, 0, false, .15f * i, 0);
        }
        assert survey.snapshot()[origin] == Grid.VISUAL_PREVIEW;
        assert survey.snapshot()[ahead] == Grid.VISUAL_PREVIEW;
        for (int i = 0; i < 3; ++i) survey.observePlane(basis, .2f, 0, true, .15f * i, 0);
        assert survey.snapshot()[ahead] < 0;
        assert survey.confirmationViews(origin) == 1;
        assert !Grid.visualStartReady(survey.snapshot(), origin);
        survey.observePlane(basis, 0, 0, true, .15f, 0);
        assert survey.snapshot()[origin] == Grid.VISUAL_PREVIEW;
        survey.observePlane(basis, 0, 0, true, .3f, 0);
        assert survey.snapshot()[origin] < 0;
        assert Grid.visualStartReady(survey.snapshot(), origin);
        survey.observe(basis, 0, .2f, 0, 255);
        survey.finishFrame(.30f, 0);
        assert survey.snapshot()[origin] == 0;
        survey.observe(basis, 0, .2f, 0, 255);
        survey.finishFrame(.45f, 0);
        assert survey.snapshot()[origin] >= 2;
    }

    static void alignDepthToGround() {
        DepthAlignment alignment = new DepthAlignment();
        int[] ground = {550, 640, 735, 840, 960, 1060};
        int[][] expected = {ground, ground, ground, ground};
        int[][] raw = {
            {830, 760, 1120, 720, 670, 790},
            {610, 790, 690, 750, 1170, 1050},
            {625, 727, 835, 955, 1091, 1205},
            {902, 640, 1000, 802, 1100, 759},
        };
        alignment.observe(0, 0, expected, raw, ground.length);
        alignment.observe(.02f, 0, expected, raw, ground.length);
        alignment.observe(.09f, 0, expected, raw, ground.length);
        assert alignment.result() == null;
        alignment.observe(.18f, 0, expected, raw, ground.length);
        DepthAlignment.Result fit = alignment.result();
        assert fit != null && fit.layout == 2 && Math.abs(fit.scale - .88) < .01;
        assert fit.matches == 18 && fit.errorMm <= 1;
        assert DepthAlignment.matches(840, 955, fit.scale);
        assert !DepthAlignment.matches(840, 740, fit.scale);
        assert DepthAlignment.imageRow(4, 90, fit.layout) == 85;
        assert DepthAlignment.imageColumn(3, 160, fit.layout) == 3;

        DepthAlignment incoherent = new DepthAlignment();
        int[][] noise = {raw[0], raw[1], raw[0], raw[3]};
        for (int i = 0; i < 5; ++i) incoherent.observe(i * .10f, 0, expected, noise, ground.length);
        assert incoherent.result() == null;
        assert DepthAlignment.localFloorMatch(840, 855, 190, 1, .75f, 8, false);
        assert !DepthAlignment.localFloorMatch(840, 855, 105, 1, .75f, 8, false);
        assert DepthAlignment.localFloorMatch(840, 955, 105, .88, .75f, 8, true);
        assert !DepthAlignment.localFloorMatch(840, 891, 190, 1, .95f, 8, false);
        assert !DepthAlignment.localFloorMatch(840, 855, 190, 1, .75f, 40, false);
        assert !DepthAlignment.localFloorMatch(840, 0, 190, 1, .75f, 8, false);

        VisionGrid local = new VisionGrid();
        VisionGrid.Basis basis = new VisionGrid.Basis(0, 0, 0, 1, 0);
        int origin = Grid.cell(0, 0);
        for (int view = 0; view < 3; ++view) {
            boolean confirmed = DepthAlignment.localFloorMatch(840, 855, 190, 1, .75f, 8, false);
            local.observePlane(basis, 0, 0, confirmed, view * .14f, 0);
            assert (local.snapshot()[origin] < 0) == (view == 2);
        }
    }

    static void manualMapping() {
        boolean[] blocked = new boolean[8 * 4];
        blocked[2 * 4] = true;
        blocked[4 * 4 + 3] = true;
        Grid g = new Grid(300, 8, 4, 1, 2, 0, 75, blocked);
        int start = g.tile(1, 2), forward = g.tile(3, 2), leftBottle = g.tile(3, 1), rightBottle = g.tile(5, 4);
        assert g.cellAt(0, 0) == start && g.worldY(start) == 75;
        assert g.cellAt(0, -76) == g.tile(1, 3);
        assert g.worldX(g.tile(8, 4)) == 2100 && g.worldY(g.tile(8, 4)) == -525;
        assert g.rowOf(rightBottle) == 5 && g.columnOf(rightBottle) == 4;
        assert !g.passable(leftBottle) && !g.passable(rightBottle);
        assert !g.passable(g.tile(0, 2)) && !g.passable(g.tile(8, 5));
        assert Pilot.manualPath(g, leftBottle).isEmpty() && Pilot.manualPath(g, rightBottle).isEmpty();
        assert Pilot.manualPath(g, g.tile(1, 1)).isEmpty(); // No immediate turn at the back edge.
        assert Pilot.manualPath(g, forward).equals(Arrays.asList(g.tile(2, 2), forward));
        assert Pilot.boardPath(g, new ArrayList<>(List.of(forward))).equals(List.of(g.tile(2, 2), forward));
        assert Pilot.boardPath(g, new ArrayList<>(List.of(leftBottle))).isEmpty();
        List<Integer> around = Pilot.manualPath(g, g.tile(7, 4));
        assert !around.isEmpty() && around.get(around.size() - 1) == g.tile(7, 4);
        assert around.stream().allMatch(g::passable);
        Frame initial = frame(1300, 500, 90, 1, 2200, 1100, 1100);
        g.accept(initial);
        assert g.cellAt(g.x, g.y) == start && Math.abs(g.heading) < 1e-9;
        assert g.waypoint(forward).equals("G 1225 1100");
        Pilot p = new Pilot();
        p.goals.add(forward);
        p.start(Pilot.Mode.ROUTE, g, 2);
        assert p.step(g, initial, 3) == 'F' && p.wireCommand(g, 'F').equals("G 1225 800");
        initial.rays[0].mm = 200;
        assert p.step(g, initial, 4) == 'S';
        assert g.evidence[leftBottle] == 8 && g.evidence[rightBottle] == 8;
        Grid restarted = g.restarted();
        assert restarted.cellAt(0, 0) == start && restarted.temporaryBlock == -1;
        assert restarted.evidence[leftBottle] == 8 && restarted.evidence[rightBottle] == 8;
    }

    public static void main(String[] args) throws Exception {
        if (args.length > 0) {
            serve(args[0]);
            return;
        }
        mapping();
        assert Frame.continuesUptime(13500, 15560, 2000);
        assert Frame.continuesUptime(0xffffff00L, 244, 500);
        assert !Frame.continuesUptime(13500, 560, 2000);
        assert !Frame.continuesUptime(-1, 560, 2000);
        paths();
        manualMapping();
        narrowCorridor();
        visualMapping();
        supplementVisualMap();
        validateDepthAgainstGround();
        alignDepthToGround();
        peripheralFrames();
        System.out.println("Android mapping, landmark correction and replanning passed");
    }
}
