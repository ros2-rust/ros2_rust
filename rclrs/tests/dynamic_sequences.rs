// Copyright 2026 Open Source Robotics Foundation, Inc.
// SPDX-License-Identifier: Apache-2.0

use rclrs::{
    BoundedSequenceValue, BoundedSequenceValueMut, DynamicBoundedSequence,
    DynamicBoundedSequenceMut, DynamicMessage, SequenceValue, SequenceValueMut, Value, ValueMut,
};
use rosidl_runtime_rs::Sequence;

#[test]
fn unbounded_primitive_fields_support_named_access() {
    let mut message =
        DynamicMessage::new("test_msgs/msg/UnboundedSequences".try_into().unwrap()).unwrap();
    let Some(ValueMut::Sequence(SequenceValueMut::Uint8Sequence(values))) =
        message.get_mut("uint8_values")
    else {
        panic!("expected a byte sequence");
    };
    let values: &mut Sequence<u8> = values;
    *values = vec![10, 20, 30].into();
    let Some(Value::Sequence(SequenceValue::Uint8Sequence(values))) = message.get("uint8_values")
    else {
        panic!("expected a byte sequence");
    };
    let values: &Sequence<u8> = values;
    assert_eq!(values.as_slice(), &[10, 20, 30]);
    assert!(message.get("string_values").is_some());
    assert!(message.get("basic_types_values").is_some());
}

#[test]
fn bounded_primitive_fields_preserve_contents_when_reset_exceeds_bound() {
    let mut message =
        DynamicMessage::new("test_msgs/msg/BoundedSequences".try_into().unwrap()).unwrap();
    let Some(ValueMut::BoundedSequence(BoundedSequenceValueMut::Uint8BoundedSequence(values))) =
        message.get_mut("uint8_values")
    else {
        panic!("expected a bounded byte sequence");
    };
    let mut values: DynamicBoundedSequenceMut<'_, u8> = values;
    values.try_reset(3).unwrap();
    values.as_mut_slice().copy_from_slice(&[10, 20, 30]);
    assert!(values.try_reset(4).is_err());
    let Some(Value::BoundedSequence(BoundedSequenceValue::Uint8BoundedSequence(values))) =
        message.get("uint8_values")
    else {
        panic!("expected a bounded byte sequence");
    };
    let values: DynamicBoundedSequence<'_, u8> = values;
    assert_eq!(values.as_slice(), &[10, 20, 30]);
    // The view must stay usable inside `catch_unwind`, by reference and by value.
    assert_eq!(
        std::panic::catch_unwind(|| values.as_slice().len()).unwrap(),
        3
    );
    assert_eq!(
        std::panic::catch_unwind(move || values.as_slice().len()).unwrap(),
        3
    );
    assert!(message.get("string_values").is_some());
    assert!(message.get("basic_types_values").is_some());
}

#[test]
fn sequence_messages_support_field_iteration_and_debug() {
    for name in ["UnboundedSequences", "BoundedSequences"] {
        let mut message =
            DynamicMessage::new(format!("test_msgs/msg/{name}").as_str().try_into().unwrap())
                .unwrap();
        let fields: Vec<_> = message
            .structure()
            .fields
            .iter()
            .map(|field| field.name.clone())
            .collect();
        for field in fields {
            assert!(message.get(&field).is_some(), "{name}.{field}");
            assert!(message.get_mut(&field).is_some(), "{name}.{field}");
        }
        assert_eq!(message.iter().count(), message.structure().fields.len());
        assert_eq!(message.iter_mut().count(), message.structure().fields.len());
        assert!(!format!("{:?}", message.view()).is_empty());
    }
}
