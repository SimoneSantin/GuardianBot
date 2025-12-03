import speech_recognition as sr

# Create a recognizer instance
recognizer = sr.Recognizer()

# Use the default system microphone
with sr.Microphone() as source:
    print("Adjusting for ambient noise...")
    recognizer.adjust_for_ambient_noise(source, duration=1)

    print("Listening...")
    audio = recognizer.listen(source)

try:
    print("Recognizing...")
    text = recognizer.recognize_google(audio)
    print("You said:", text)

except sr.UnknownValueError:
    print("Could not understand audio.")

except sr.RequestError as e:
    print("Could not request results; check your Internet connection:", e)
 