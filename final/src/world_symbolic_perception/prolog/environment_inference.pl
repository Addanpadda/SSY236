% Created by Antigravity Gemini Neon 4
% Checked and revised 16-12-2026
/**
 * SSY236 Robot Environment Inference Knowledge Base (SWI-Prolog)
 *
 * Loads the Protégé OWL ontology (../ontology/robot_environment.owl) via
 * SWI-Prolog's Semantic Web libraries and defines inference predicates
 * connected to the ontology's class hierarchy and object properties.
 *
 * Example usage in swipl:
 *   ?- consult('environment_inference.pl').
 *   ?- load_environment_ontology.
 *   ?- room_wall(main_room, Wall).
 *   ?- book_in_bookshelf(Book, Shelf).
 *   ?- decoration_on_wall(Decoration, Wall).
 *   ?- object_on(Obj, Surface).
 *   ?- can_robot_manipulate(tiago, Obj).
 */

:- module(environment_inference, [
    load_environment_ontology/0,
    load_environment_ontology/1,
    instance_of_class/2,
    subclass_of/2,
    is_stationary/1,
    is_movable/1,
    object_on/2,
    book_in_bookshelf/2,
    decoration_on_wall/2,
    room_wall/2,
    object_in_room/2,
    object_supported_by/2,
    spatially_adjacent/2,
    can_robot_manipulate/2,
    assert_spatial_relation/3,
    retract_spatial_relation/3,
    assert_observed_object/1,
    assert_robot_near/2,
    clear_robot_near/1,
    same_surface/2,
    inferred_reachable_movable/2,
    inferred_class_on_surface/2,
    inferred_object_category/2,
    collect_runtime_inferences/1,
    run_json_server/0,
    run_json_server/1
]).

:- use_module(library(semweb/rdf_db)).
:- use_module(library(semweb/rdfs)).
:- use_module(library(sgml)).
:- use_module(library(solution_sequences)).
:- use_module(library(http/json)).

:- rdf_register_prefix(env, 'http://www.chalmers.se/ssy236/robot_environment#').

:- dynamic prolog_source_dir/1.
:- dynamic loaded_ontology_path/1.
:- dynamic loaded_ontology_format/1.
:- prolog_load_context(directory, Dir),
   retractall(prolog_source_dir(_)),
   assertz(prolog_source_dir(Dir)).

%% Helper: convert between short local names (e.g. book_1, 'Walls') and full env IRIs.
env_iri(ShortOrIri, Iri) :-
    (   atom(ShortOrIri),
        sub_atom(ShortOrIri, 0, _, _, 'http://')
    ->  Iri = ShortOrIri
    ;   nonvar(ShortOrIri)
    ->  rdf_global_id(env:ShortOrIri, Iri)
    ;   rdf_global_id(env:ShortOrIri, Iri)
    ).

iri_local_name(Iri, Local) :-
    rdf_global_id(env:Local, Iri),
    !.
iri_local_name(Iri, Iri).

%% load_environment_ontology
%  Loads ../ontology/robot_environment.owl relative to this Prolog file.
load_environment_ontology :-
    prolog_source_dir(PrologDir),
    atomic_list_concat([PrologDir, '/../ontology/robot_environment.owl'], OntologyPath),
    absolute_file_name(OntologyPath, AbsPath),
    load_environment_ontology(AbsPath).

%% load_environment_ontology(+OwlFilePath)
%  Loads a Protégé .owl ontology file into the SWI-Prolog RDF store.
%  Automatically detects and supports both OWL/XML (<Ontology ...>) and
%  RDF/XML (<rdf:RDF ...>) serializations.
load_environment_ontology(OwlFilePath) :-
    absolute_file_name(OwlFilePath, AbsPath),
    rdf_reset_db,
    retractall(loaded_ontology_path(_)),
    retractall(loaded_ontology_format(_)),
    assertz(loaded_ontology_path(AbsPath)),
    detect_owl_root(AbsPath, Root),
    (   Root = element('http://www.w3.org/2002/07/owl#':'Ontology', Attrs, Children)
    ->  load_owl_xml_dom(Attrs, Children),
        assertz(loaded_ontology_format(owl_xml))
    ;   rdf_load(AbsPath, [format(xml)]),
        assertz(loaded_ontology_format(rdf_xml))
    ).

detect_owl_root(AbsPath, Root) :-
    load_xml(AbsPath, Nodes, [dialect(xmlns), space(remove)]),
    member(Root, Nodes),
    Root = element(_, _, _),
    !.

%% ============================================================================
%% 0. Native OWL/XML (.owl) Loader into SWI-Prolog RDF Store
%% ============================================================================

load_owl_xml_dom(Attrs, Children) :-
    owl_xml_base(Attrs, BaseIri),
    owl_xml_prefixes(Children, BaseIri, Prefixes),
    (   member(''-DefaultNs, Prefixes)
    ->  rdf_register_prefix(env, DefaultNs, [force(true)])
    ;   true
    ),
    (   member(ontologyIRI=OntIri, Attrs)
    ->  owl_assert_type(OntIri, 'http://www.w3.org/2002/07/owl#Ontology')
    ;   true
    ),
    maplist(owl_process_element(BaseIri, Prefixes), Children).

owl_xml_base(Attrs, BaseIri) :-
    (   member('http://www.w3.org/XML/1998/namespace':base=Base, Attrs)
    ->  BaseIri = Base
    ;   member('xml:base'=Base, Attrs)
    ->  BaseIri = Base
    ;   member(ontologyIRI=Base, Attrs)
    ->  BaseIri = Base
    ;   BaseIri = 'http://www.chalmers.se/ssy236/robot_environment'
    ).

owl_xml_prefixes(Children, BaseIri, Prefixes) :-
    findall(Name-Iri, (
        member(element(_:'Prefix', PAttrs, _), Children),
        member(name=Name, PAttrs),
        member('IRI'=Iri, PAttrs)
    ), Explicit),
    (   member(''-_, Explicit)
    ->  Prefixes = Explicit
    ;   atomic_list_concat([BaseIri, '#'], DefaultBase),
        Prefixes = [''-DefaultBase | Explicit]
    ).

owl_resolve_iri(Attrs, BaseIri, Prefixes, FullIri) :-
    (   member('IRI'=Raw, Attrs)
    ->  owl_expand_iri(Raw, BaseIri, Prefixes, FullIri)
    ;   member(abbreviatedIRI=Abbr, Attrs)
    ->  owl_expand_abbreviated(Abbr, BaseIri, Prefixes, FullIri)
    ).

owl_expand_iri(Raw, BaseIri, Prefixes, FullIri) :-
    (   (   sub_atom(Raw, 0, _, _, 'http://')
        ;   sub_atom(Raw, 0, _, _, 'https://')
        ;   sub_atom(Raw, 0, _, _, 'urn:')
        )
    ->  FullIri = Raw
    ;   sub_atom(Raw, 0, 1, _, '#')
    ->  atom_concat(BaseIri, Raw, FullIri)
    ;   member(''-DefaultNs, Prefixes)
    ->  atom_concat(DefaultNs, Raw, FullIri)
    ;   atomic_list_concat([BaseIri, '#', Raw], FullIri)
    ).

owl_expand_abbreviated(Abbr, BaseIri, Prefixes, FullIri) :-
    (   sub_atom(Abbr, Before, 1, After, ':')
    ->  sub_atom(Abbr, 0, Before, _, PrefixName),
        Skip is Before + 1,
        sub_atom(Abbr, Skip, After, 0, Local),
        (   member(PrefixName-Ns, Prefixes)
        ->  atom_concat(Ns, Local, FullIri)
        ;   owl_standard_prefix(PrefixName, Ns)
        ->  atom_concat(Ns, Local, FullIri)
        ;   atomic_list_concat([BaseIri, '#', Local], FullIri)
        )
    ;   owl_expand_iri(Abbr, BaseIri, Prefixes, FullIri)
    ).

owl_standard_prefix(owl,  'http://www.w3.org/2002/07/owl#').
owl_standard_prefix(rdf,  'http://www.w3.org/1999/02/22-rdf-syntax-ns#').
owl_standard_prefix(rdfs, 'http://www.w3.org/2000/01/rdf-schema#').
owl_standard_prefix(xsd,  'http://www.w3.org/2001/XMLSchema#').

owl_assert_type(Subject, TypeIri) :-
    rdf_global_id(rdf:type, RdfType),
    rdf_assert(Subject, RdfType, TypeIri).

owl_literal_value(element(_:'Literal', LAttrs, LContent), LiteralTerm) :-
    (   LContent = [Text]
    ->  true
    ;   atomic_list_concat(LContent, Text)
    ),
    (   member(datatypeIRI=DT, LAttrs)
    ->  LiteralTerm = literal(type(DT, Text))
    ;   (   member('http://www.w3.org/XML/1998/namespace':lang=Lang, LAttrs)
        ;   member('xml:lang'=Lang, LAttrs)
        )
    ->  LiteralTerm = literal(lang(Lang, Text))
    ;   LiteralTerm = literal(Text)
    ).

owl_elem_local(element(_:Local, Attrs, Children), Local, Attrs, Children) :- !.
owl_elem_local(element(Local, Attrs, Children), Local, Attrs, Children).

owl_entity_iri(Elem, BaseIri, Prefixes, Iri) :-
    owl_elem_local(Elem, Local, Attrs, Content),
    (   Local == 'IRI',
        Content = [Raw]
    ->  owl_expand_iri(Raw, BaseIri, Prefixes, Iri)
    ;   owl_resolve_iri(Attrs, BaseIri, Prefixes, Iri)
    ).

owl_is_annotation(Elem) :-
    owl_elem_local(Elem, 'Annotation', _, _).

owl_process_element(BaseIri, Prefixes, Elem) :-
    owl_elem_local(Elem, Local, _Attrs, RawChildren),
    exclude(owl_is_annotation, RawChildren, Children),
    owl_handle_axiom(Local, Children, BaseIri, Prefixes),
    !.
owl_process_element(_, _, _).

owl_handle_axiom('Declaration', [Target], BaseIri, Prefixes) :-
    owl_elem_local(Target, Kind, TAttrs, _),
    owl_resolve_iri(TAttrs, BaseIri, Prefixes, Iri),
    owl_declaration_type(Kind, OwlType),
    owl_assert_type(Iri, OwlType).

owl_handle_axiom('SubClassOf', [SubElem, SuperElem], BaseIri, Prefixes) :-
    owl_entity_iri(SubElem, BaseIri, Prefixes, SubIri),
    owl_entity_iri(SuperElem, BaseIri, Prefixes, SuperIri),
    rdf_global_id(rdfs:subClassOf, SubClassOf),
    rdf_assert(SubIri, SubClassOf, SuperIri).

owl_handle_axiom('ClassAssertion', [ClassElem, IndElem], BaseIri, Prefixes) :-
    owl_entity_iri(ClassElem, BaseIri, Prefixes, ClassIri),
    owl_entity_iri(IndElem, BaseIri, Prefixes, IndIri),
    owl_assert_type(IndIri, ClassIri).

owl_handle_axiom('ObjectPropertyAssertion', [PropElem, SubjElem, ObjElem], BaseIri, Prefixes) :-
    owl_entity_iri(PropElem, BaseIri, Prefixes, PropIri),
    owl_entity_iri(SubjElem, BaseIri, Prefixes, SubjIri),
    owl_entity_iri(ObjElem, BaseIri, Prefixes, ObjIri),
    rdf_assert(SubjIri, PropIri, ObjIri).

owl_handle_axiom('DataPropertyAssertion', [PropElem, SubjElem, LitElem], BaseIri, Prefixes) :-
    owl_entity_iri(PropElem, BaseIri, Prefixes, PropIri),
    owl_entity_iri(SubjElem, BaseIri, Prefixes, SubjIri),
    owl_literal_value(LitElem, LitTerm),
    rdf_assert(SubjIri, PropIri, LitTerm).

owl_handle_axiom('SubObjectPropertyOf', [SubElem, SuperElem], BaseIri, Prefixes) :-
    owl_entity_iri(SubElem, BaseIri, Prefixes, SubIri),
    owl_entity_iri(SuperElem, BaseIri, Prefixes, SuperIri),
    rdf_global_id(rdfs:subPropertyOf, SubPropOf),
    rdf_assert(SubIri, SubPropOf, SuperIri).

owl_handle_axiom('InverseObjectProperties', [P1Elem, P2Elem], BaseIri, Prefixes) :-
    owl_entity_iri(P1Elem, BaseIri, Prefixes, P1Iri),
    owl_entity_iri(P2Elem, BaseIri, Prefixes, P2Iri),
    rdf_assert(P1Iri, 'http://www.w3.org/2002/07/owl#inverseOf', P2Iri).

owl_handle_axiom('ObjectPropertyDomain', [PropElem, DomElem], BaseIri, Prefixes) :-
    owl_entity_iri(PropElem, BaseIri, Prefixes, PropIri),
    owl_entity_iri(DomElem, BaseIri, Prefixes, DomIri),
    rdf_global_id(rdfs:domain, RdfsDomain),
    rdf_assert(PropIri, RdfsDomain, DomIri).

owl_handle_axiom('ObjectPropertyRange', [PropElem, RangeElem], BaseIri, Prefixes) :-
    owl_entity_iri(PropElem, BaseIri, Prefixes, PropIri),
    owl_entity_iri(RangeElem, BaseIri, Prefixes, RangeIri),
    rdf_global_id(rdfs:range, RdfsRange),
    rdf_assert(PropIri, RdfsRange, RangeIri).

owl_handle_axiom('DataPropertyDomain', [PropElem, DomElem], BaseIri, Prefixes) :-
    owl_entity_iri(PropElem, BaseIri, Prefixes, PropIri),
    owl_entity_iri(DomElem, BaseIri, Prefixes, DomIri),
    rdf_global_id(rdfs:domain, RdfsDomain),
    rdf_assert(PropIri, RdfsDomain, DomIri).

owl_handle_axiom('DataPropertyRange', [PropElem, RangeElem], BaseIri, Prefixes) :-
    owl_entity_iri(PropElem, BaseIri, Prefixes, PropIri),
    owl_entity_iri(RangeElem, BaseIri, Prefixes, RangeIri),
    rdf_global_id(rdfs:range, RdfsRange),
    rdf_assert(PropIri, RdfsRange, RangeIri).

owl_handle_axiom('DisjointClasses', ClassElems, BaseIri, Prefixes) :-
    maplist(owl_entity_iri_rev(BaseIri, Prefixes), ClassElems, Iris),
    forall(
        (   nth0(I, Iris, C1),
            nth0(J, Iris, C2),
            I < J
        ),
        rdf_assert(C1, 'http://www.w3.org/2002/07/owl#disjointWith', C2)
    ).

owl_handle_axiom('AnnotationAssertion', [PropElem, SubjElem, ValElem], BaseIri, Prefixes) :-
    owl_entity_iri(PropElem, BaseIri, Prefixes, PropIri),
    owl_entity_iri(SubjElem, BaseIri, Prefixes, SubjIri),
    (   owl_literal_value(ValElem, ValTerm)
    ->  rdf_assert(SubjIri, PropIri, ValTerm)
    ;   owl_entity_iri(ValElem, BaseIri, Prefixes, ValIri)
    ->  rdf_assert(SubjIri, PropIri, ValIri)
    ;   true
    ).

owl_entity_iri_rev(BaseIri, Prefixes, Elem, Iri) :-
    owl_entity_iri(Elem, BaseIri, Prefixes, Iri).

owl_declaration_type('Class',              'http://www.w3.org/2002/07/owl#Class').
owl_declaration_type('ObjectProperty',     'http://www.w3.org/2002/07/owl#ObjectProperty').
owl_declaration_type('DataProperty',       'http://www.w3.org/2002/07/owl#DatatypeProperty').
owl_declaration_type('AnnotationProperty', 'http://www.w3.org/2002/07/owl#AnnotationProperty').
owl_declaration_type('NamedIndividual',    'http://www.w3.org/2002/07/owl#NamedIndividual').


%% ============================================================================
%% 1. Class Hierarchy Predicates (Protégé rdfs:subClassOf / rdf:type)
%% ============================================================================

%% instance_of_class(?Individual, ?ClassName)
%  Succeeds when Individual is an instance of ClassName (including via any
%  ancestor class in the multi-level Protégé hierarchy).
instance_of_class(Individual, ClassName) :-
    ( nonvar(Individual) -> env_iri(Individual, IndIri) ; true ),
    ( nonvar(ClassName)  -> env_iri(ClassName, ClassIri) ; true ),
    rdfs_individual_of(IndIri, ClassIri),
    iri_local_name(IndIri, Individual),
    iri_local_name(ClassIri, ClassName).

%% subclass_of(?SubClass, ?SuperClass)
%  Queries transitive subclass relationships defined in the Protégé ontology.
subclass_of(SubClass, SuperClass) :-
    ( nonvar(SubClass)   -> env_iri(SubClass, SubIri) ; true ),
    ( nonvar(SuperClass) -> env_iri(SuperClass, SuperIri) ; true ),
    rdfs_subclass_of(SubIri, SuperIri),
    SubIri \= SuperIri,
    iri_local_name(SubIri, SubClass),
    iri_local_name(SuperIri, SuperClass).

%% is_stationary(?Object)
%  True if Object belongs to StationaryObject (Walls, Furniture, WallDecoration, etc.).
is_stationary(Object) :-
    instance_of_class(Object, 'StationaryObject').

%% is_movable(?Object)
%  True if Object belongs to MovableObject (Book, BeverageContainer, Dishware, etc.).
is_movable(Object) :-
    instance_of_class(Object, 'MovableObject').


%% ============================================================================
%% 2. Ontology Relation Predicates (connecting to OWL ObjectProperties)
%% ============================================================================

%% object_on(?Object, ?Surface)
%  Connects to the ontology relation env:on (e.g., bowl on cafe_table, beer on table).
object_on(Object, Surface) :-
    ( nonvar(Object)  -> env_iri(Object, ObjIri) ; true ),
    ( nonvar(Surface) -> env_iri(Surface, SurfIri) ; true ),
    rdf_has(ObjIri, env:on, SurfIri),
    iri_local_name(ObjIri, Object),
    iri_local_name(SurfIri, Surface).

%% book_in_bookshelf(?Book, ?Bookshelf)
%  Connects to env:inShelfOf and verifies Book and Bookshelf ontology classes.
book_in_bookshelf(Book, Bookshelf) :-
    ( nonvar(Book)      -> env_iri(Book, BookIri) ; true ),
    ( nonvar(Bookshelf) -> env_iri(Bookshelf, ShelfIri) ; true ),
    rdf_has(BookIri, env:inShelfOf, ShelfIri),
    rdfs_individual_of(BookIri, env:'Book'),
    rdfs_individual_of(ShelfIri, env:'Bookshelf'),
    iri_local_name(BookIri, Book),
    iri_local_name(ShelfIri, Bookshelf).

%% decoration_on_wall(?Decoration, ?Wall)
%  Connects to env:mountedOn and verifies WallDecoration and Walls classes
%  (e.g., painting mounted on wall_west).
decoration_on_wall(Decoration, Wall) :-
    ( nonvar(Decoration) -> env_iri(Decoration, DecIri) ; true ),
    ( nonvar(Wall)       -> env_iri(Wall, WallIri) ; true ),
    rdf_has(DecIri, env:mountedOn, WallIri),
    rdfs_individual_of(DecIri, env:'WallDecoration'),
    rdfs_individual_of(WallIri, env:'Walls'),
    iri_local_name(DecIri, Decoration),
    iri_local_name(WallIri, Wall).

%% room_wall(?Room, ?Wall)
%  Connects to env:surrounds and env:hasBoundaryWall to identify the walls
%  enclosing a room (e.g., wall_north, wall_south, wall_east, wall_west -> main_room).
room_wall(Room, Wall) :-
    ( nonvar(Room) -> env_iri(Room, RoomIri) ; true ),
    ( nonvar(Wall) -> env_iri(Wall, WallIri) ; true ),
    distinct(RoomIri-WallIri, (
        (   rdf_has(WallIri, env:surrounds, RoomIri)
        ;   rdf_has(RoomIri, env:hasBoundaryWall, WallIri)
        ),
        rdfs_individual_of(RoomIri, env:'Room'),
        rdfs_individual_of(WallIri, env:'Walls')
    )),
    iri_local_name(RoomIri, Room),
    iri_local_name(WallIri, Wall).

%% object_supported_by(?Object, ?Support)
%  Unified support inference across env:on, env:inShelfOf, and env:mountedOn.
object_supported_by(Object, Support) :-
    object_on(Object, Support).
object_supported_by(Object, Support) :-
    book_in_bookshelf(Object, Support).
object_supported_by(Object, Support) :-
    decoration_on_wall(Object, Support).

%% object_in_room(?Entity, ?Room)
%  Connects to env:locatedIn directly, or transitively infers that an object
%  supported by another object located in Room is also in Room.
object_in_room(Entity, Room) :-
    distinct(Entity-Room, object_in_room_raw(Entity, Room)).

object_in_room_raw(Entity, Room) :-
    ( nonvar(Entity) -> env_iri(Entity, EntIri) ; true ),
    ( nonvar(Room)   -> env_iri(Room, RoomIri) ; true ),
    rdf_has(EntIri, env:locatedIn, RoomIri),
    rdfs_individual_of(RoomIri, env:'Room'),
    iri_local_name(EntIri, Entity),
    iri_local_name(RoomIri, Room).
object_in_room_raw(Entity, Room) :-
    object_supported_by(Entity, Support),
    ( nonvar(Support) -> env_iri(Support, SupIri) ; true ),
    ( nonvar(Room)    -> env_iri(Room, RoomIri) ; true ),
    rdf_has(SupIri, env:locatedIn, RoomIri),
    rdfs_individual_of(RoomIri, env:'Room'),
    iri_local_name(RoomIri, Room).

%% spatially_adjacent(?Obj1, ?Obj2)
%  Connects to env:leftOf and env:rightOf to infer symmetric lateral adjacency.
spatially_adjacent(Obj1, Obj2) :-
    ( nonvar(Obj1) -> env_iri(Obj1, Iri1) ; true ),
    ( nonvar(Obj2) -> env_iri(Obj2, Iri2) ; true ),
    distinct(Iri1-Iri2, (
        rdf_has(Iri1, env:leftOf, Iri2)
    ;   rdf_has(Iri1, env:rightOf, Iri2)
    ;   rdf_has(Iri2, env:leftOf, Iri1)
    ;   rdf_has(Iri2, env:rightOf, Iri1)
    )),
    iri_local_name(Iri1, Obj1),
    iri_local_name(Iri2, Obj2).

%% can_robot_manipulate(?Robot, ?Object)
%  High-level inference: a Robot can manipulate an Object if the Object is a
%  MovableObject (not a StationaryObject like Walls or Painting) located in the
%  same Room as the Robot.
can_robot_manipulate(Robot, Object) :-
    instance_of_class(Robot, 'Robot'),
    is_movable(Object),
    object_in_room(Robot, Room),
    object_in_room(Object, Room).


%% ============================================================================
%% 3. Runtime Fact Updates & Inference (ROS 2 perception / navigation / KB)
%% ============================================================================

:- dynamic runtime_observed/1.
:- dynamic runtime_relation/3.
:- dynamic runtime_robot_near/2.

%% assert_spatial_relation(+Subject, +Relation, +Object)
%  Dynamically asserts a spatial relation (e.g. on, leftOf, rightOf, inShelfOf,
%  mountedOn, locatedIn) into the live RDF graph and marks it as runtime-observed.
assert_spatial_relation(Subject, Relation, Object) :-
    env_iri(Subject, SubjIri),
    env_iri(Relation, RelIri),
    env_iri(Object, ObjIri),
    (   rdf(SubjIri, RelIri, ObjIri)
    ->  true
    ;   rdf_assert(SubjIri, RelIri, ObjIri)
    ),
    assert_observed_object(Subject),
    assert_observed_object(Object),
    (   runtime_relation(Subject, Relation, Object)
    ->  true
    ;   assertz(runtime_relation(Subject, Relation, Object))
    ).

%% retract_spatial_relation(+Subject, +Relation, +Object)
%  Removes a spatial relation triple from the live RDF graph.
retract_spatial_relation(Subject, Relation, Object) :-
    env_iri(Subject, SubjIri),
    env_iri(Relation, RelIri),
    env_iri(Object, ObjIri),
    rdf_retractall(SubjIri, RelIri, ObjIri),
    retractall(runtime_relation(Subject, Relation, Object)).

%% assert_observed_object(+Object)
%  Marks an object as perceived at runtime by perception/navigation.
assert_observed_object(Object) :-
    (   runtime_observed(Object)
    ->  true
    ;   assertz(runtime_observed(Object))
    ).

%% assert_robot_near(+Robot, +Object)
%  Records that Robot is currently near Object based on navigation/pose updates.
assert_robot_near(Robot, Object) :-
    assert_observed_object(Object),
    (   runtime_robot_near(Robot, Object)
    ->  true
    ;   assertz(runtime_robot_near(Robot, Object))
    ).

%% clear_robot_near(+Robot)
%  Clears previous proximity facts before refreshing from the latest robot pose.
clear_robot_near(Robot) :-
    retractall(runtime_robot_near(Robot, _)).

%% same_surface(?Obj1, ?Obj2)
%  Infers that two distinct runtime-observed objects rest on the same supporting
%  surface (using env:on in the live RDF graph).
same_surface(Obj1, Obj2) :-
    distinct(Obj1-Obj2, (
        runtime_observed(Obj1),
        runtime_observed(Obj2),
        object_on(Obj1, Surface),
        object_on(Obj2, Surface),
        Obj1 \= Obj2
    )).

%% inferred_reachable_movable(?Robot, ?Object)
%  Infers that Robot can currently reach and manipulate Object by combining
%  live navigation proximity (runtime_robot_near) with ontology reasoning
%  (can_robot_manipulate -> Robot, MovableObject, same Room).
inferred_reachable_movable(Robot, Object) :-
    distinct(Robot-Object, (
        runtime_robot_near(Robot, Object),
        can_robot_manipulate(Robot, Object)
    )).

%% inferred_class_on_surface(?ObjectClass, ?SurfaceClass)
%  Generalizes runtime-observed on(Obj, Surface) relations into ontology
%  class-level knowledge (e.g., BeverageContainer -> Table, Dishware -> Table).
leaf_object_class('BeverageContainer').
leaf_object_class('Dishware').
leaf_object_class('Book').
leaf_object_class('Painting').

leaf_support_class('Table').
leaf_support_class('Bookshelf').
leaf_support_class('TrashCan').
leaf_support_class('Walls').

inferred_class_on_surface(ObjClass, SurfaceClass) :-
    distinct(ObjClass-SurfaceClass, (
        runtime_relation(Obj, on, Surface),
        leaf_object_class(ObjClass),
        instance_of_class(Obj, ObjClass),
        leaf_support_class(SurfaceClass),
        instance_of_class(Surface, SurfaceClass)
    )).

%% inferred_object_category(?Object, ?Category)
%  Infers the top-level mobility category ('MovableObject' or 'StationaryObject')
%  of a runtime-observed object from the Protégé ontology hierarchy.
inferred_object_category(Object, 'MovableObject') :-
    runtime_observed(Object),
    is_movable(Object).
inferred_object_category(Object, 'StationaryObject') :-
    runtime_observed(Object),
    is_stationary(Object).

%% collect_runtime_inferences(-InferencesList)
%  Collects all currently derived runtime inferences as a list of JSON-ready
%  dicts: _{fluent, param_name, param_value, value}.
collect_runtime_inferences(Inferences) :-
    findall(
        _{fluent: 'inferred_object_category', param_name: 'Object', param_value: Obj, value: Cat},
        inferred_object_category(Obj, Cat),
        CatList
    ),
    findall(
        _{fluent: 'inferred_in_room', param_name: 'Object', param_value: Obj, value: Room},
        distinct(Obj-Room, (runtime_observed(Obj), object_in_room(Obj, Room))),
        RoomList
    ),
    findall(
        _{fluent: 'inferred_same_surface', param_name: 'Object', param_value: O1, value: O2},
        same_surface(O1, O2),
        SurfList
    ),
    findall(
        _{fluent: 'inferred_class_on_surface', param_name: 'ObjectClass', param_value: OC, value: SC},
        inferred_class_on_surface(OC, SC),
        ClassList
    ),
    findall(
        _{fluent: 'inferred_reachable_movable', param_name: 'Robot', param_value: R, value: Obj},
        inferred_reachable_movable(R, Obj),
        ReachList
    ),
    append([CatList, RoomList, SurfList, ClassList, ReachList], Inferences).


%% ============================================================================
%% 4. Persistent JSON-over-stdio Server (for ROS 2 prolog_inference_node)
%% ============================================================================

run_json_server :-
    set_stream(user_input, encoding(utf8)),
    set_stream(user_output, encoding(utf8)),
    load_environment_ontology,
    emit_ready_message,
    json_server_loop.

run_json_server(OwlFilePath) :-
    set_stream(user_input, encoding(utf8)),
    set_stream(user_output, encoding(utf8)),
    load_environment_ontology(OwlFilePath),
    emit_ready_message,
    json_server_loop.

emit_ready_message :-
    ( loaded_ontology_path(Path) -> true ; Path = '' ),
    ( loaded_ontology_format(Fmt) -> true ; Fmt = unknown ),
    rdf_statistics(triples(Triples)),
    json_write_dict(
        user_output,
        _{status: ready, ontology: Path, format: Fmt, triples: Triples},
        [width(0)]
    ),
    nl(user_output),
    flush_output(user_output).

json_server_loop :-
    read_line_to_string(user_input, Line),
    (   Line == end_of_file
    ->  true
    ;   Line == ""
    ->  json_server_loop
    ;   catch(
            handle_json_line(Line, Reply),
            Error,
            (   message_to_string(Error, Msg),
                Reply = _{status: error, error: Msg}
            )
        ),
        json_write_dict(user_output, Reply, [width(0)]),
        nl(user_output),
        flush_output(user_output),
        json_server_loop
    ).

handle_json_line(Line, Reply) :-
    atom_json_dict(Line, Req, []),
    Cmd = Req.cmd,
    handle_cmd(Cmd, Req, Reply).

handle_cmd("assert_relation", Req, _{status: ok}) :-
    atom_string(S, Req.subject),
    atom_string(R, Req.relation),
    atom_string(O, Req.object),
    assert_spatial_relation(S, R, O).

handle_cmd("assert_observed", Req, _{status: ok}) :-
    atom_string(O, Req.object),
    assert_observed_object(O).

handle_cmd("set_robot_near", Req, _{status: ok}) :-
    atom_string(Robot, Req.robot),
    clear_robot_near(Robot),
    forall(
        member(ObjStr, Req.objects),
        (   atom_string(Obj, ObjStr),
            assert_robot_near(Robot, Obj)
        )
    ).

handle_cmd("infer", _Req, _{status: ok, inferences: Inferences}) :-
    collect_runtime_inferences(Inferences).

handle_cmd("load_ontology", Req, _{status: ok, ontology: Path, format: Fmt, triples: Triples}) :-
    atom_string(OwlPath, Req.path),
    load_environment_ontology(OwlPath),
    ( loaded_ontology_path(Path) -> true ; Path = OwlPath ),
    ( loaded_ontology_format(Fmt) -> true ; Fmt = unknown ),
    rdf_statistics(triples(Triples)).

handle_cmd("reset_runtime", _Req, _{status: ok}) :-
    retractall(runtime_observed(_)),
    retractall(runtime_relation(_, _, _)),
    retractall(runtime_robot_near(_, _)),
    (   loaded_ontology_path(Path)
    ->  load_environment_ontology(Path)
    ;   load_environment_ontology
    ).

handle_cmd(Other, _Req, _{status: error, error: Msg}) :-
    format(string(Msg), 'Unknown command: ~w', [Other]).
