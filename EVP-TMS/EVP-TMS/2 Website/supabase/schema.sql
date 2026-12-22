-- EVP-TMS database for Supabase
-- How to use: Supabase dashboard > SQL Editor > New query > paste this whole file > Run.
-- Safe to run again: it drops and recreates the EVP-TMS tables.

-- ------------------------------------------------------------------ clean start
drop table if exists signal_model cascade;
drop table if exists signal_log cascade;
drop table if exists trips cascade;
drop table if exists requests cascade;
drop table if exists approach_counts cascade;
drop table if exists roads cascade;
drop table if exists vehicles cascade;
drop table if exists intersections cascade;
drop table if exists dispatchers cascade;
drop function if exists is_dispatcher();

-- ------------------------------------------------------------------ tables
-- Road network (graph): intersections are nodes, roads are weighted edges
create table intersections (
  id    int primary key check (id >= 0),           -- 0 = A, 1 = B, ...
  type  text not null default 'S' check (type in ('S', 'H', 'F')),  -- S signal junction, H hospital, F fire station
  name  text not null,
  lat   double precision not null,
  lng   double precision not null
);

create table roads (
  id           bigint generated always as identity primary key,
  u            int not null references intersections(id),
  v            int not null references intersections(id),
  travel_time  int not null check (travel_time > 0),  -- seconds at 36 km/h (road length / 10 m/s)
  oneway       boolean not null default false,         -- true: can only be driven from u to v
  check (u <> v)
);

-- Cars waiting on each approach road (in the real world: from cameras / sensors)
create table approach_counts (
  from_id     int not null references intersections(id),
  to_id       int not null references intersections(id),
  cars        int not null default 0 check (cars >= 0),
  heavy       int not null default 0 check (heavy >= 0),   -- buses / trucks among them
  updated_at  timestamptz not null default now(),
  primary key (from_id, to_id)
);

-- Registered emergency vehicles. A request for any other vehicle is refused.
create table vehicles (
  id      text primary key,
  type    text not null check (type in ('ambulance', 'fire')),
  home    int references intersections(id),   -- the station it is always dispatched from
  active  boolean not null default true
);

-- People allowed to send emergency requests (dispatch verification)
create table dispatchers (
  user_id  uuid primary key references auth.users(id) on delete cascade,
  name     text
);

create table requests (
  id           bigint generated always as identity primary key,
  vehicle_id   text not null references vehicles(id),
  source       int not null references intersections(id),
  destination  int references intersections(id),          -- an intersection, or null when the incident is on a road
  incident     jsonb,                                      -- incident on a road: {u, v, f, lat, lng} (f = fraction from u to v)
  severity     int not null check (severity between 1 and 5),
  return_to    int references intersections(id),   -- where to take the patient after pickup (null = no return)
  status       text not null default 'waiting' check (status in ('waiting', 'dispatched', 'rejected')),
  created_by   uuid default auth.uid(),
  created_at   timestamptz not null default now(),
  check (source <> destination)
);

-- A planned emergency trip: route from Dijkstra + signal plan for every stop
create table trips (
  id           bigint generated always as identity primary key,
  request_id   bigint references requests(id) on delete set null,
  code         text not null,                 -- e.g. R12
  vehicle_id   text not null references vehicles(id),
  severity     int not null,
  path         int[] not null,                -- intersections on the route
  arrival      double precision[] not null,   -- seconds from start to each intersection
  start_clock  double precision not null,     -- shared clock when the vehicle starts
  total_time   double precision not null,
  wait_time    double precision not null default 0,
  stops        jsonb not null,                -- [{node, from, arrival, queueLength, leadTime, changeAt}]
  leg          int not null default 1 check (leg in (1, 2)),   -- 1 = to the incident, 2 = back with the patient
  return_to    int references intersections(id),               -- leg 1 only: where it goes after pickup
  parent_code  text,                                           -- leg 2 only: code of the outbound trip
  incident     jsonb,                                          -- incident on a road (both legs), see requests.incident
  created_at   timestamptz not null default now()
);
-- only one return trip per outbound trip, even if two dispatcher browsers plan it at once
create unique index trips_one_return on trips(parent_code) where parent_code is not null;

-- Learned signal timing (one row): clearance = intercept + perVehicle*vehicles + perHeavy*heavy
create table signal_model (
  id          int primary key check (id = 1),
  params      jsonb not null,
  updated_at  timestamptz not null default now()
);

create table signal_log (
  id          bigint generated always as identity primary key,
  clock       double precision,
  message     text not null,
  created_at  timestamptz not null default now()
);

-- ------------------------------------------------------------------ security
-- Everyone can see the map; only dispatchers can see emergencies or create / change anything.
create function is_dispatcher() returns boolean
language sql stable security definer set search_path = public as $$
  select exists (select 1 from dispatchers where user_id = auth.uid());
$$;

alter table intersections   enable row level security;
alter table roads           enable row level security;
alter table approach_counts enable row level security;
alter table vehicles        enable row level security;
alter table dispatchers     enable row level security;
alter table requests        enable row level security;
alter table trips           enable row level security;
alter table signal_log      enable row level security;
alter table signal_model    enable row level security;

create policy "public read" on intersections   for select using (true);
create policy "public read" on roads           for select using (true);
create policy "public read" on approach_counts for select using (true);
create policy "public read" on vehicles        for select using (true);
create policy "dispatchers read" on requests   for select using (is_dispatcher());   -- emergencies are private
create policy "dispatchers read" on trips      for select using (is_dispatcher());   -- emergencies are private
create policy "dispatchers read" on signal_log for select using (is_dispatcher());   -- emergencies are private
create policy "public read" on signal_model    for select using (true);
create policy "see own dispatcher row" on dispatchers for select using (user_id = auth.uid());

create policy "dispatchers write" on requests        for insert with check (is_dispatcher());
create policy "dispatchers update" on requests       for update using (is_dispatcher());
create policy "dispatchers write" on trips           for insert with check (is_dispatcher());
create policy "dispatchers write" on signal_log      for insert with check (is_dispatcher());
create policy "dispatchers update" on approach_counts for update using (is_dispatcher());
create policy "dispatchers write" on signal_model    for insert with check (is_dispatcher());
create policy "dispatchers update" on signal_model   for update using (is_dispatcher());

-- ------------------------------------------------------------------ live updates
alter publication supabase_realtime add table requests, trips, signal_log, approach_counts, signal_model;

-- ------------------------------------------------------------------ sample data (ISLAMABAD)
-- Signal junctions from OpenStreetMap (highway=traffic_signals); travel times from OSRM road distances at 36 km/h.
insert into intersections (id, type, name, lat, lng) values
  (0, 'F', 'Fire Department', 33.6996, 73.07314),
  (1, 'H', 'PIMS Hospital', 33.70221, 73.05264),
  (2, 'H', 'Poly Clinic', 33.7211, 73.08281),
  (3, 'H', 'Shifa Hospital', 33.67592, 73.0668),
  (4, 'S', '7th Avenue F-6', 33.73135, 73.06152),
  (5, 'S', 'Shaheed-e-Millat Rd', 33.72944, 73.07762),
  (6, 'S', 'Parbat Rd F-6', 33.72594, 73.06456),
  (7, 'S', 'Marvi Rd F-7', 33.71509, 73.06233),
  (8, 'S', 'Srinagar Hwy', 33.70959, 73.0956),
  (9, 'S', 'Jinnah Ave G-7', 33.70884, 73.05395),
  (10, 'S', 'Suhrwardy Rd G-7', 33.7036, 73.08214),
  (11, 'S', 'G-8/1 Signal', 33.70105, 73.04272),
  (12, 'S', 'G-8 Street 22', 33.69089, 73.05523),
  (13, 'S', 'I-8 Markaz', 33.67539, 73.07182),
  (14, 'S', 'H-8 Service Rd', 33.67419, 73.0665);

insert into roads (u, v, travel_time, oneway) values
  (0, 1, 369, false),
  (0, 2, 384, true),
  (0, 5, 489, true),
  (0, 8, 618, true),
  (0, 9, 427, false),
  (0, 10, 107, false),
  (0, 11, 433, true),
  (0, 12, 339, false),
  (0, 13, 477, false),
  (0, 14, 528, false),
  (2, 1, 622, true),
  (1, 3, 469, true),
  (1, 8, 1037, false),
  (1, 9, 226, false),
  (1, 10, 600, false),
  (1, 11, 244, false),
  (1, 12, 338, false),
  (1, 13, 586, false),
  (1, 14, 479, false),
  (2, 4, 317, false),
  (2, 5, 175, false),
  (2, 6, 256, true),
  (2, 7, 247, false),
  (2, 8, 650, true),
  (2, 9, 330, false),
  (2, 10, 298, false),
  (12, 2, 622, true),
  (2, 13, 798, false),
  (14, 2, 762, true),
  (8, 3, 577, true),
  (9, 3, 425, true),
  (10, 3, 485, true),
  (11, 3, 524, true),
  (12, 3, 370, true),
  (3, 14, 50, false),
  (4, 5, 251, false),
  (4, 6, 91, false),
  (4, 7, 257, false),
  (4, 8, 876, true),
  (4, 9, 368, false),
  (4, 10, 368, false),
  (4, 13, 868, true),
  (5, 6, 154, false),
  (5, 7, 303, false),
  (5, 8, 353, true),
  (5, 9, 527, false),
  (5, 10, 376, false),
  (12, 5, 727, true),
  (14, 5, 867, true),
  (6, 7, 175, false),
  (6, 8, 830, true),
  (6, 9, 294, false),
  (6, 10, 322, false),
  (7, 8, 815, true),
  (7, 9, 123, false),
  (7, 10, 361, false),
  (8, 9, 714, false),
  (8, 10, 186, false),
  (8, 11, 720, false),
  (8, 12, 490, false),
  (8, 13, 621, false),
  (8, 14, 587, false),
  (9, 10, 443, false),
  (9, 11, 150, false),
  (9, 12, 294, false),
  (9, 13, 500, false),
  (9, 14, 435, false),
  (10, 11, 531, false),
  (10, 12, 399, false),
  (10, 13, 513, false),
  (10, 14, 495, false),
  (11, 12, 228, false),
  (13, 11, 567, true),
  (11, 14, 533, false),
  (12, 14, 380, false),
  (13, 14, 66, false);

insert into approach_counts (from_id, to_id, cars, heavy) values
  (0, 5, 8, 2),
  (0, 8, 12, 0),
  (0, 9, 7, 1),
  (0, 10, 8, 0),
  (0, 11, 3, 0),
  (0, 12, 3, 0),
  (0, 13, 7, 0),
  (0, 14, 7, 1),
  (1, 8, 3, 1),
  (1, 9, 2, 0),
  (1, 10, 10, 0),
  (1, 11, 8, 3),
  (1, 12, 3, 1),
  (1, 13, 11, 2),
  (1, 14, 8, 1),
  (2, 4, 6, 0),
  (2, 5, 3, 3),
  (2, 6, 10, 0),
  (2, 7, 2, 0),
  (2, 8, 5, 0),
  (2, 9, 4, 2),
  (2, 10, 11, 3),
  (2, 13, 12, 2),
  (3, 14, 2, 1),
  (4, 5, 8, 1),
  (4, 6, 2, 1),
  (4, 7, 12, 1),
  (4, 8, 9, 0),
  (4, 9, 6, 2),
  (4, 10, 6, 0),
  (4, 13, 7, 2),
  (5, 4, 12, 2),
  (5, 6, 4, 0),
  (5, 7, 3, 2),
  (5, 8, 3, 0),
  (5, 9, 10, 1),
  (5, 10, 7, 0),
  (6, 4, 6, 3),
  (6, 5, 11, 2),
  (6, 7, 10, 1),
  (6, 8, 4, 0),
  (6, 9, 11, 1),
  (6, 10, 7, 0),
  (7, 4, 4, 0),
  (7, 5, 4, 1),
  (7, 6, 3, 1),
  (7, 8, 5, 0),
  (7, 9, 11, 0),
  (7, 10, 9, 3),
  (8, 9, 6, 1),
  (8, 10, 5, 1),
  (8, 11, 10, 1),
  (8, 12, 7, 0),
  (8, 13, 4, 2),
  (8, 14, 4, 0),
  (9, 4, 9, 2),
  (9, 5, 6, 1),
  (9, 6, 3, 0),
  (9, 7, 11, 1),
  (9, 8, 10, 2),
  (9, 10, 4, 0),
  (9, 11, 3, 2),
  (9, 12, 7, 3),
  (9, 13, 8, 1),
  (9, 14, 5, 0),
  (10, 4, 10, 2),
  (10, 5, 10, 0),
  (10, 6, 10, 0),
  (10, 7, 14, 2),
  (10, 8, 13, 1),
  (10, 9, 8, 1),
  (10, 11, 5, 1),
  (10, 12, 12, 2),
  (10, 13, 9, 1),
  (10, 14, 6, 0),
  (11, 8, 12, 2),
  (11, 9, 10, 3),
  (11, 10, 9, 2),
  (11, 12, 3, 3),
  (11, 14, 7, 0),
  (12, 5, 12, 0),
  (12, 8, 6, 2),
  (12, 9, 6, 0),
  (12, 10, 10, 2),
  (12, 11, 4, 2),
  (12, 14, 4, 3),
  (13, 8, 7, 2),
  (13, 9, 4, 1),
  (13, 10, 11, 2),
  (13, 11, 11, 0),
  (13, 14, 12, 0),
  (14, 5, 7, 0),
  (14, 8, 8, 2),
  (14, 9, 8, 0),
  (14, 10, 5, 2),
  (14, 11, 12, 0),
  (14, 12, 8, 0),
  (14, 13, 14, 2);

insert into vehicles (id, type, home) values
  ('AMB-01', 'ambulance', 1), ('AMB-02', 'ambulance', 2), ('FIRE-03', 'fire', 0);

-- ------------------------------------------------------------------ make yourself a dispatcher
-- 1. Authentication > Users > Add user > Create new user (your email + a password, tick Auto Confirm).
-- 2. Then run this line with your email:
--    insert into dispatchers (user_id, name) select id, 'Main dispatcher' from auth.users where email = 'you@example.com';

-- ------------------------------------------------------------------ table permissions
-- New Supabase projects don't give the website's roles access to new tables automatically.
-- the database checks the shape of saved data (see security_update.sql)
-- L5 + M3: the database itself checks the shape of what is saved, so even a dispatcher
-- account cannot store text where numbers belong, or huge amounts of data.
alter table requests drop constraint if exists requests_incident_ok;
alter table requests add constraint requests_incident_ok check (
  incident is null or (
    jsonb_typeof(incident) = 'object'
    and jsonb_typeof(incident->'u') = 'number' and jsonb_typeof(incident->'v') = 'number'
    and jsonb_typeof(incident->'f') = 'number'
    and jsonb_typeof(incident->'lat') = 'number' and jsonb_typeof(incident->'lng') = 'number'
  )
);

alter table trips drop constraint if exists trips_shape_ok;
alter table trips add constraint trips_shape_ok check (
  severity between 1 and 5
  and length(code) <= 20
  and cardinality(path) between 2 and 40
  and cardinality(arrival) = cardinality(path)
  and jsonb_typeof(stops) = 'array' and jsonb_array_length(stops) <= 40
  and (incident is null or (
    jsonb_typeof(incident) = 'object'
    and jsonb_typeof(incident->'u') = 'number' and jsonb_typeof(incident->'v') = 'number'
    and jsonb_typeof(incident->'f') = 'number'
    and jsonb_typeof(incident->'lat') = 'number' and jsonb_typeof(incident->'lng') = 'number'
  ))
);

alter table signal_log drop constraint if exists signal_log_size_ok;
alter table signal_log add constraint signal_log_size_ok check (length(message) <= 1000);

-- at most one trip each way per request (stops double dispatch of the same request)
create unique index trips_one_per_leg on trips(request_id, leg) where request_id is not null;


-- These grants open the door; the row level security policies above still decide who may do what.
grant usage on schema public to anon, authenticated;
grant select on all tables in schema public to anon, authenticated;
grant insert, update on requests, trips, signal_log, approach_counts, signal_model to authenticated;
grant usage, select on all sequences in schema public to authenticated;
grant execute on function is_dispatcher() to anon, authenticated;
